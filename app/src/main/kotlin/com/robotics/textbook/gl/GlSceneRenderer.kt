package com.robotics.textbook.gl

import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import com.robotics.textbook.diagnostics.CrashStore
import com.robotics.textbook.math.SO3
import com.robotics.textbook.math.Vec3
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

data class SceneVector(
    val value: Vec3,
    val r: Float,
    val g: Float,
    val b: Float,
    val inBodyFrame: Boolean = true
)

data class SceneState(
    val bodyRotation: SO3 = SO3.IDENTITY,
    val vectors: List<SceneVector> = emptyList(),
    val showGrid: Boolean = true,
    val showUnitSphere: Boolean = true,
    val showWorldAxes: Boolean = true
)

/**
 * Minimal, reusable OpenGL ES 3.0 renderer for robotics 3D visualizations:
 * - Reference grid & unit sphere wireframe (S^2)
 * - Shaded 3D smartphone slab with top-bezel marker and RGB body frame triad
 * - Dynamic 3D vector arrows (specific force, angular velocity, magnetic field, etc.)
 */
class GlSceneRenderer(
    val camera: OrbitCamera = OrbitCamera()
) : GLSurfaceView.Renderer {

    @Volatile
    var sceneState: SceneState = SceneState()

    private var aspectRatio: Float = 1f
    private var lineProgram: Int = 0
    private var uMvpLoc: Int = -1

    private var gridVertexCount = 0
    private var gridBuffer: FloatBuffer? = null

    private var sphereVertexCount = 0
    private var sphereBuffer: FloatBuffer? = null

    private var phoneSolidVertexCount = 0
    private var phoneSolidBuffer: FloatBuffer? = null

    private var phoneEdgeVertexCount = 0
    private var phoneEdgeBuffer: FloatBuffer? = null

    private var worldAxesVertexCount = 0
    private var worldAxesBuffer: FloatBuffer? = null

    private val dynamicLineData = FloatArray(MAX_DYNAMIC_FLOATS)
    private val dynamicLineBuffer: FloatBuffer = ByteBuffer
        .allocateDirect(MAX_DYNAMIC_FLOATS * 4)
        .order(ByteOrder.nativeOrder())
        .asFloatBuffer()

    private val mvpMatrix = FloatArray(16)
    private val identity4x4 = FloatArray(16).apply { Matrix.setIdentityM(this, 0) }

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES30.glClearColor(0.043f, 0.063f, 0.106f, 1f) // #0B101B obsidian slate
        GLES30.glEnable(GLES30.GL_DEPTH_TEST)
        GLES30.glEnable(GLES30.GL_BLEND)
        GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)

        lineProgram = buildProgram(VERTEX_SHADER, FRAGMENT_SHADER)
        if (lineProgram != 0) {
            uMvpLoc = GLES30.glGetUniformLocation(lineProgram, "uMvp")
            CrashStore.logInfo("OpenGL", "ES 3.0 shader program compiled (vendor=${GLES30.glGetString(GLES30.GL_RENDERER)})")
        }

        buildStaticGeometry()
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES30.glViewport(0, 0, width, height)
        aspectRatio = if (height > 0) width.toFloat() / height.toFloat() else 1f
    }

    override fun onDrawFrame(gl: GL10?) {
        GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)
        if (lineProgram == 0) return

        val state = sceneState
        val vp = camera.computeViewProjection(aspectRatio)
        val bodyModel = state.bodyRotation.matrix.toOpenGl4x4()

        GLES30.glUseProgram(lineProgram)

        // 1. Static world elements (grid, unit sphere, faint world ENU triad)
        GLES30.glUniformMatrix4fv(uMvpLoc, 1, false, vp, 0)
        if (state.showGrid) {
            GLES30.glLineWidth(1.5f)
            gridBuffer?.let { drawBuffer(it, gridVertexCount, GLES30.GL_LINES) }
        }
        if (state.showUnitSphere) {
            GLES30.glLineWidth(1.5f)
            sphereBuffer?.let { drawBuffer(it, sphereVertexCount, GLES30.GL_LINES) }
        }
        if (state.showWorldAxes) {
            GLES30.glLineWidth(2.5f)
            worldAxesBuffer?.let { drawBuffer(it, worldAxesVertexCount, GLES30.GL_LINES) }
        }

        // 2. Shaded phone body slab + crisp wireframe edges (in body frame)
        Matrix.multiplyMM(mvpMatrix, 0, vp, 0, bodyModel, 0)
        GLES30.glUniformMatrix4fv(uMvpLoc, 1, false, mvpMatrix, 0)
        phoneSolidBuffer?.let { drawBuffer(it, phoneSolidVertexCount, GLES30.GL_TRIANGLES) }
        GLES30.glLineWidth(2.5f)
        phoneEdgeBuffer?.let { drawBuffer(it, phoneEdgeVertexCount, GLES30.GL_LINES) }

        // 3. Dynamic body axes + live sensor arrows (transformed into world frame)
        GLES30.glUniformMatrix4fv(uMvpLoc, 1, false, vp, 0)
        val dynVerts = fillDynamicVectors(state)
        if (dynVerts > 0) {
            GLES30.glLineWidth(5.5f)
            drawBuffer(dynamicLineBuffer, dynVerts, GLES30.GL_LINES)
        }
    }

    private fun fillDynamicVectors(state: SceneState): Int {
        var idx = 0
        fun putVertex(p: Vec3, r: Float, g: Float, b: Float, a: Float = 1f) {
            if (idx + FLOATS_PER_VERTEX > MAX_DYNAMIC_FLOATS) return
            dynamicLineData[idx++] = p.x.toFloat()
            dynamicLineData[idx++] = p.y.toFloat()
            dynamicLineData[idx++] = p.z.toFloat()
            dynamicLineData[idx++] = r
            dynamicLineData[idx++] = g
            dynamicLineData[idx++] = b
            dynamicLineData[idx++] = a
        }

        fun putArrow(tip: Vec3, r: Float, g: Float, b: Float, a: Float = 1f) {
            val len = tip.norm()
            if (len < 1e-4) return
            putVertex(Vec3.ZERO, r, g, b, a)
            putVertex(tip, r, g, b, a)

            val dir = tip / len
            val ref = if (abs(dir.z) < 0.9) Vec3.UNIT_Z else Vec3.UNIT_X
            val u = (dir cross ref).normalized()
            val v = (dir cross u).normalized()
            val headLen = (len * 0.16).coerceIn(0.06, 0.22)
            val headRad = headLen * 0.45
            val base = tip - dir * headLen

            val barbs = arrayOf(base + u * headRad, base - u * headRad, base + v * headRad, base - v * headRad)
            for (barb in barbs) {
                putVertex(tip, r, g, b, a)
                putVertex(barb, r, g, b, a)
            }
        }

        // Body coordinate frame triad (X=Red, Y=Green, Z=Blue)
        val rot = state.bodyRotation
        putArrow(rot * Vec3(1.15, 0.0, 0.0), 0.96f, 0.25f, 0.37f) // +X
        putArrow(rot * Vec3(0.0, 1.15, 0.0), 0.13f, 0.77f, 0.37f) // +Y
        putArrow(rot * Vec3(0.0, 0.0, 1.15), 0.22f, 0.74f, 0.97f) // +Z

        // Live sensor vectors
        for (sv in state.vectors) {
            val vecWorld = if (sv.inBodyFrame) rot * sv.value else sv.value
            putArrow(vecWorld, sv.r, sv.g, sv.b, 1f)
        }

        dynamicLineBuffer.clear()
        dynamicLineBuffer.put(dynamicLineData, 0, idx)
        dynamicLineBuffer.position(0)
        return idx / FLOATS_PER_VERTEX
    }

    private fun buildStaticGeometry() {
        // 1. Reference horizontal grid at z = -0.8
        val gridVerts = mutableListOf<Float>()
        val zGrid = -0.8f
        val extent = 2.0f
        val step = 0.5f
        var x = -extent
        while (x <= extent + 0.001f) {
            val alpha = if (abs(x) < 0.01f) 0.32f else 0.14f
            addLine(gridVerts, x, -extent, zGrid, x, extent, zGrid, 0.45f, 0.55f, 0.70f, alpha)
            addLine(gridVerts, -extent, x, zGrid, extent, x, zGrid, 0.45f, 0.55f, 0.70f, alpha)
            x += step
        }
        gridVertexCount = gridVerts.size / FLOATS_PER_VERTEX
        gridBuffer = toFloatBuffer(gridVerts)

        // 2. Unit sphere great circles (XY, YZ, XZ) of radius 1.0
        val sphereVerts = mutableListOf<Float>()
        val segs = 48
        for (i in 0 until segs) {
            val a0 = (2.0 * PI * i / segs).toFloat()
            val a1 = (2.0 * PI * (i + 1) / segs).toFloat()
            val c0 = cos(a0)
            val s0 = sin(a0)
            val c1 = cos(a1)
            val s1 = sin(a1)
            addLine(sphereVerts, c0, s0, 0f, c1, s1, 0f, 0.30f, 0.45f, 0.65f, 0.28f)
            addLine(sphereVerts, c0, 0f, s0, c1, 0f, s1, 0.30f, 0.45f, 0.65f, 0.22f)
            addLine(sphereVerts, 0f, c0, s0, 0f, c1, s1, 0.30f, 0.45f, 0.65f, 0.22f)
        }
        sphereVertexCount = sphereVerts.size / FLOATS_PER_VERTEX
        sphereBuffer = toFloatBuffer(sphereVerts)

        // 3. Subtle World reference triad (longer, translucent)
        val wAxes = mutableListOf<Float>()
        addLine(wAxes, 0f, 0f, 0f, 1.8f, 0f, 0f, 0.96f, 0.25f, 0.37f, 0.30f)
        addLine(wAxes, 0f, 0f, 0f, 0f, 1.8f, 0f, 0.13f, 0.77f, 0.37f, 0.30f)
        addLine(wAxes, 0f, 0f, 0f, 0f, 0f, 1.8f, 0.22f, 0.74f, 0.97f, 0.30f)
        worldAxesVertexCount = wAxes.size / FLOATS_PER_VERTEX
        worldAxesBuffer = toFloatBuffer(wAxes)

        // 4. Shaded 3D smartphone slab (width X=0.52, height Y=1.06, thickness Z=0.07)
        val hx = 0.26f
        val hy = 0.53f
        val hz = 0.035f
        val solid = mutableListOf<Float>()
        // Top (+Z, screen face — brighter slate blue)
        addQuad(solid, -hx, -hy, hz, hx, -hy, hz, hx, hy, hz, -hx, hy, hz, 0.18f, 0.27f, 0.42f, 0.75f)
        // Small notch/earpiece bar near +Y on screen face so top of phone is unmistakable
        addQuad(solid, -0.09f, hy - 0.08f, hz + 0.002f, 0.09f, hy - 0.08f, hz + 0.002f, 0.09f, hy - 0.04f, hz + 0.002f, -0.09f, hy - 0.04f, hz + 0.002f, 0.22f, 0.74f, 0.97f, 0.95f)
        // Back (-Z — darker charcoal)
        addQuad(solid, -hx, hy, -hz, hx, hy, -hz, hx, -hy, -hz, -hx, -hy, -hz, 0.09f, 0.12f, 0.18f, 0.80f)
        // Sides
        addQuad(solid, hx, -hy, -hz, hx, hy, -hz, hx, hy, hz, hx, -hy, hz, 0.25f, 0.33f, 0.46f, 0.80f)
        addQuad(solid, -hx, hy, -hz, -hx, -hy, -hz, -hx, -hy, hz, -hx, hy, hz, 0.20f, 0.28f, 0.40f, 0.80f)
        addQuad(solid, -hx, hy, hz, hx, hy, hz, hx, hy, -hz, -hx, hy, -hz, 0.28f, 0.38f, 0.52f, 0.80f)
        addQuad(solid, -hx, -hy, -hz, hx, -hy, -hz, hx, -hy, hz, -hx, -hy, hz, 0.15f, 0.20f, 0.30f, 0.80f)
        phoneSolidVertexCount = solid.size / FLOATS_PER_VERTEX
        phoneSolidBuffer = toFloatBuffer(solid)

        // 5. Crisp wireframe outline around the phone slab
        val edges = mutableListOf<Float>()
        val er = 0.58f
        val eg = 0.72f
        val eb = 0.88f
        val ea = 0.90f
        addLine(edges, -hx, -hy, hz, hx, -hy, hz, er, eg, eb, ea)
        addLine(edges, hx, -hy, hz, hx, hy, hz, er, eg, eb, ea)
        addLine(edges, hx, hy, hz, -hx, hy, hz, er, eg, eb, ea)
        addLine(edges, -hx, hy, hz, -hx, -hy, hz, er, eg, eb, ea)

        addLine(edges, -hx, -hy, -hz, hx, -hy, -hz, er, eg, eb, 0.45f)
        addLine(edges, hx, -hy, -hz, hx, hy, -hz, er, eg, eb, 0.45f)
        addLine(edges, hx, hy, -hz, -hx, hy, -hz, er, eg, eb, 0.45f)
        addLine(edges, -hx, hy, -hz, -hx, -hy, -hz, er, eg, eb, 0.45f)

        addLine(edges, -hx, -hy, -hz, -hx, -hy, hz, er, eg, eb, 0.65f)
        addLine(edges, hx, -hy, -hz, hx, -hy, hz, er, eg, eb, 0.65f)
        addLine(edges, hx, hy, -hz, hx, hy, hz, er, eg, eb, 0.65f)
        addLine(edges, -hx, hy, -hz, -hx, hy, hz, er, eg, eb, 0.65f)
        phoneEdgeVertexCount = edges.size / FLOATS_PER_VERTEX
        phoneEdgeBuffer = toFloatBuffer(edges)
    }

    private fun drawBuffer(buffer: FloatBuffer, vertexCount: Int, mode: Int) {
        val stride = FLOATS_PER_VERTEX * 4
        buffer.position(0)
        GLES30.glEnableVertexAttribArray(0)
        GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, stride, buffer)
        buffer.position(3)
        GLES30.glEnableVertexAttribArray(1)
        GLES30.glVertexAttribPointer(1, 4, GLES30.GL_FLOAT, false, stride, buffer)

        GLES30.glDrawArrays(mode, 0, vertexCount)

        GLES30.glDisableVertexAttribArray(0)
        GLES30.glDisableVertexAttribArray(1)
    }

    private fun buildProgram(vsSrc: String, fsSrc: String): Int {
        val vs = compileShader(GLES30.GL_VERTEX_SHADER, vsSrc)
        val fs = compileShader(GLES30.GL_FRAGMENT_SHADER, fsSrc)
        if (vs == 0 || fs == 0) return 0

        val program = GLES30.glCreateProgram()
        GLES30.glAttachShader(program, vs)
        GLES30.glAttachShader(program, fs)
        GLES30.glLinkProgram(program)

        val linkStatus = IntArray(1)
        GLES30.glGetProgramiv(program, GLES30.GL_LINK_STATUS, linkStatus, 0)
        if (linkStatus[0] == 0) {
            val log = GLES30.glGetProgramInfoLog(program)
            CrashStore.logError("OpenGL", "Program link failed: $log")
            GLES30.glDeleteProgram(program)
            return 0
        }
        GLES30.glDeleteShader(vs)
        GLES30.glDeleteShader(fs)
        return program
    }

    private fun compileShader(type: Int, src: String): Int {
        val shader = GLES30.glCreateShader(type)
        GLES30.glShaderSource(shader, src)
        GLES30.glCompileShader(shader)

        val compiled = IntArray(1)
        GLES30.glGetShaderiv(shader, GLES30.GL_COMPILE_STATUS, compiled, 0)
        if (compiled[0] == 0) {
            val log = GLES30.glGetShaderInfoLog(shader)
            val kind = if (type == GLES30.GL_VERTEX_SHADER) "Vertex" else "Fragment"
            CrashStore.logError("OpenGL", "$kind shader compile failed: $log")
            GLES30.glDeleteShader(shader)
            return 0
        }
        return shader
    }

    private fun addLine(
        out: MutableList<Float>,
        x0: Float, y0: Float, z0: Float,
        x1: Float, y1: Float, z1: Float,
        r: Float, g: Float, b: Float, a: Float
    ) {
        out.add(x0); out.add(y0); out.add(z0); out.add(r); out.add(g); out.add(b); out.add(a)
        out.add(x1); out.add(y1); out.add(z1); out.add(r); out.add(g); out.add(b); out.add(a)
    }

    private fun addQuad(
        out: MutableList<Float>,
        x0: Float, y0: Float, z0: Float,
        x1: Float, y1: Float, z1: Float,
        x2: Float, y2: Float, z2: Float,
        x3: Float, y3: Float, z3: Float,
        r: Float, g: Float, b: Float, a: Float
    ) {
        fun push(x: Float, y: Float, z: Float) {
            out.add(x); out.add(y); out.add(z); out.add(r); out.add(g); out.add(b); out.add(a)
        }
        push(x0, y0, z0); push(x1, y1, z1); push(x2, y2, z2)
        push(x0, y0, z0); push(x2, y2, z2); push(x3, y3, z3)
    }

    private fun toFloatBuffer(list: List<Float>): FloatBuffer {
        val arr = FloatArray(list.size) { list[it] }
        return ByteBuffer.allocateDirect(arr.size * 4)
            .order(ByteOrder.nativeOrder())
            .asFloatBuffer()
            .apply {
                put(arr)
                position(0)
            }
    }

    companion object {
        private const val FLOATS_PER_VERTEX = 7 // x, y, z, r, g, b, a
        private const val MAX_DYNAMIC_FLOATS = 4096 * FLOATS_PER_VERTEX

        private const val VERTEX_SHADER = """#version 300 es
            layout(location = 0) in vec3 aPos;
            layout(location = 1) in vec4 aColor;
            uniform mat4 uMvp;
            out vec4 vColor;
            void main() {
                gl_Position = uMvp * vec4(aPos, 1.0);
                vColor = aColor;
            }
        """

        private const val FRAGMENT_SHADER = """#version 300 es
            precision mediump float;
            in vec4 vColor;
            out vec4 fragColor;
            void main() {
                fragColor = vColor;
            }
        """
    }
}
