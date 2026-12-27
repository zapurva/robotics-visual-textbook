package com.robotics.textbook.gl

import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import com.robotics.textbook.BuildConfig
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
    val inBodyFrame: Boolean = true,
    val origin: Vec3 = Vec3.ZERO
)

data class SceneBody(
    val rotation: SO3,
    val offset: Vec3 = Vec3.ZERO,
    val wireframeR: Float = 0.98f,
    val wireframeG: Float = 0.75f,
    val wireframeB: Float = 0.14f,
    val wireframeOnly: Boolean = false,
    val drawAxes: Boolean = true
)

data class SceneTrail(
    val points: List<Vec3>,
    val r: Float,
    val g: Float,
    val b: Float,
    val breakJumpThreshold: Double = 1.5,
    val fadeAlongTrail: Boolean = true
)

data class ScenePointCloud(
    val points: List<Vec3>,
    val r: Float,
    val g: Float,
    val b: Float,
    val alpha: Float = 0.92f
)

data class SceneState(
    val bodyRotation: SO3 = SO3.IDENTITY,
    val vectors: List<SceneVector> = emptyList(),
    val showGrid: Boolean = true,
    val showUnitSphere: Boolean = true,
    val showWorldAxes: Boolean = true,
    val showPrimaryBody: Boolean = true,
    val primaryOffset: Vec3 = Vec3.ZERO,
    val secondaryBodies: List<SceneBody> = emptyList(),
    val trails: List<SceneTrail> = emptyList(),
    val pointClouds: List<ScenePointCloud> = emptyList()
)

/**
 * Reusable OpenGL ES 3.0 renderer for robotics 3D visualizations:
 * - GPU-resident VBOs for static reference grid, unit sphere, world axes, and smartphone slab
 * - Opaque back-face-culled primary & secondary 3D smartphone slabs
 * - Camera-facing ribbon-extruded triads, wireframes, vectors & trails (immune to mobile 1px glLineWidth clamping)
 * - DPI-scaled circular 3D point clouds (magnetometer ellipsoid samples, landmarks)
 */
class GlSceneRenderer(
    val camera: OrbitCamera = OrbitCamera()
) : GLSurfaceView.Renderer {

    @Volatile
    var sceneState: SceneState = SceneState()

    @Volatile
    var pointSizePx: Float = 0f

    private var aspectRatio: Float = 1f
    private var lineProgram: Int = 0
    private var uMvpLoc: Int = -1
    private var uPointSizeLoc: Int = -1
    private var uIsPointLoc: Int = -1
    private var minPointSize: Float = 1f
    private var maxPointSize: Float = 64f

    // Static geometry CPU staging buffers (built once) + GPU VBO handles (re-uploaded on EGL context create)
    private var staticCpuBuilt = false
    private var gridVertexCount = 0
    private var gridBuffer: FloatBuffer? = null
    private var gridVbo = 0

    private var sphereVertexCount = 0
    private var sphereBuffer: FloatBuffer? = null
    private var sphereVbo = 0

    private var phoneSolidVertexCount = 0
    private var phoneSolidBuffer: FloatBuffer? = null
    private var phoneSolidVbo = 0

    private var phoneEdgeVertexCount = 0
    private var phoneEdgeBuffer: FloatBuffer? = null
    private var phoneEdgeVbo = 0

    private var worldAxesVertexCount = 0
    private var worldAxesBuffer: FloatBuffer? = null
    private var worldAxesVbo = 0

    private val dynamicTriData = FloatArray(MAX_DYNAMIC_FLOATS)
    private val dynamicTriBuffer: FloatBuffer = ByteBuffer
        .allocateDirect(MAX_DYNAMIC_FLOATS * 4)
        .order(ByteOrder.nativeOrder())
        .asFloatBuffer()

    private val pointCloudData = FloatArray(MAX_POINT_FLOATS)
    private val pointCloudBuffer: FloatBuffer = ByteBuffer
        .allocateDirect(MAX_POINT_FLOATS * 4)
        .order(ByteOrder.nativeOrder())
        .asFloatBuffer()

    // Pre-allocated per-frame scratch storage (avoids GL-thread GC churn)
    private val vpMatrix = FloatArray(16)
    private val modelMatrix = FloatArray(16)
    private val mvpMatrix = FloatArray(16)
    private val wireframeCorners = Array(8) { Vec3.ZERO }

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES30.glClearColor(0.043f, 0.063f, 0.106f, 1f) // #0B101B obsidian slate
        GLES30.glEnable(GLES30.GL_DEPTH_TEST)
        GLES30.glEnable(GLES30.GL_BLEND)
        GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
        GLES30.glCullFace(GLES30.GL_BACK)

        val ptRange = FloatArray(2)
        GLES30.glGetFloatv(GLES30.GL_ALIASED_POINT_SIZE_RANGE, ptRange, 0)
        if (ptRange[1] >= ptRange[0] && ptRange[1] > 0f) {
            minPointSize = ptRange[0]
            maxPointSize = ptRange[1]
        }

        // Clear stale handles if EGL context was recreated
        lineProgram = 0
        gridVbo = 0
        sphereVbo = 0
        phoneSolidVbo = 0
        phoneEdgeVbo = 0
        worldAxesVbo = 0

        lineProgram = buildProgram(VERTEX_SHADER, FRAGMENT_SHADER)
        if (lineProgram != 0) {
            uMvpLoc = GLES30.glGetUniformLocation(lineProgram, "uMvp")
            uPointSizeLoc = GLES30.glGetUniformLocation(lineProgram, "uPointSize")
            uIsPointLoc = GLES30.glGetUniformLocation(lineProgram, "uIsPoint")
            CrashStore.logInfo("OpenGL", "ES 3.0 shader program compiled (renderer=${GLES30.glGetString(GLES30.GL_RENDERER)})")
        }

        if (!staticCpuBuilt) {
            buildStaticGeometry()
            staticCpuBuilt = true
        }
        uploadStaticVbos()
        checkGlError("onSurfaceCreated")
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES30.glViewport(0, 0, width, height)
        aspectRatio = if (height > 0) width.toFloat() / height.toFloat() else 1f
    }

    override fun onDrawFrame(gl: GL10?) {
        GLES30.glDepthMask(true)
        GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)
        if (lineProgram == 0) return

        val state = sceneState
        camera.computeViewProjection(aspectRatio, vpMatrix)
        val eyePos = camera.eyePosition()

        GLES30.glUseProgram(lineProgram)
        GLES30.glUniform1i(uIsPointLoc, 0)
        val effectivePointSize = if (pointSizePx > 0f) pointSizePx else 14f
        GLES30.glUniform1f(uPointSizeLoc, effectivePointSize.coerceIn(minPointSize, maxPointSize))

        // 1. Opaque back-face-culled phone slabs first (depth writes ON -> clean self-occlusion, zero punch-out)
        GLES30.glEnable(GLES30.GL_CULL_FACE)
        GLES30.glDepthMask(true)
        if (state.showPrimaryBody && phoneSolidVbo != 0) {
            writeOpenGl4x4(state.bodyRotation, state.primaryOffset, modelMatrix)
            Matrix.multiplyMM(mvpMatrix, 0, vpMatrix, 0, modelMatrix, 0)
            GLES30.glUniformMatrix4fv(uMvpLoc, 1, false, mvpMatrix, 0)
            drawVbo(phoneSolidVbo, phoneSolidVertexCount, GLES30.GL_TRIANGLES)
        }
        if (phoneSolidVbo != 0) {
            for (body in state.secondaryBodies) {
                if (!body.wireframeOnly) {
                    writeOpenGl4x4(body.rotation, body.offset, modelMatrix)
                    Matrix.multiplyMM(mvpMatrix, 0, vpMatrix, 0, modelMatrix, 0)
                    GLES30.glUniformMatrix4fv(uMvpLoc, 1, false, mvpMatrix, 0)
                    drawVbo(phoneSolidVbo, phoneSolidVertexCount, GLES30.GL_TRIANGLES)
                }
            }
        }
        GLES30.glDisable(GLES30.GL_CULL_FACE)

        // 2. Translucent background/reference hairlines from static GPU VBOs (depth test ON, depth write OFF)
        GLES30.glDepthMask(false)
        GLES30.glLineWidth(1.0f)
        GLES30.glUniformMatrix4fv(uMvpLoc, 1, false, vpMatrix, 0)
        if (state.showGrid && gridVbo != 0) {
            drawVbo(gridVbo, gridVertexCount, GLES30.GL_LINES)
        }
        if (state.showUnitSphere && sphereVbo != 0) {
            drawVbo(sphereVbo, sphereVertexCount, GLES30.GL_LINES)
        }
        if (state.showWorldAxes && worldAxesVbo != 0) {
            drawVbo(worldAxesVbo, worldAxesVertexCount, GLES30.GL_LINES)
        }
        if (state.showPrimaryBody && phoneEdgeVbo != 0) {
            writeOpenGl4x4(state.bodyRotation, state.primaryOffset, modelMatrix)
            Matrix.multiplyMM(mvpMatrix, 0, vpMatrix, 0, modelMatrix, 0)
            GLES30.glUniformMatrix4fv(uMvpLoc, 1, false, mvpMatrix, 0)
            drawVbo(phoneEdgeVbo, phoneEdgeVertexCount, GLES30.GL_LINES)
        }

        // 3. Dynamic camera-facing ribbon pass (triads, wireframes, trails, 3-sigma ellipses, live vectors)
        // Rendered as GL_TRIANGLES so thickness is portable across Mali/Adreno ES 3.0 GPUs.
        GLES30.glUniformMatrix4fv(uMvpLoc, 1, false, vpMatrix, 0)
        val dynVerts = fillDynamicRibbons(state, eyePos)
        if (dynVerts > 0) {
            drawBuffer(dynamicTriBuffer, dynVerts, GLES30.GL_TRIANGLES)
        }

        // 4. Circular DPI-scaled 3D Point clouds (depth test ON, depth write OFF)
        if (state.pointClouds.isNotEmpty()) {
            val ptCount = fillPointClouds(state)
            if (ptCount > 0) {
                GLES30.glUniform1i(uIsPointLoc, 1)
                drawBuffer(pointCloudBuffer, ptCount, GLES30.GL_POINTS)
                GLES30.glUniform1i(uIsPointLoc, 0)
            }
        }

        // Restore depth write before returning so next frame's glClear(GL_DEPTH_BUFFER_BIT) always works
        GLES30.glDepthMask(true)
        checkGlError("onDrawFrame")
    }

    private fun fillPointClouds(state: SceneState): Int {
        var idx = 0
        for (cloud in state.pointClouds) {
            for (p in cloud.points) {
                if (idx + FLOATS_PER_VERTEX > MAX_POINT_FLOATS) break
                pointCloudData[idx++] = p.x.toFloat()
                pointCloudData[idx++] = p.y.toFloat()
                pointCloudData[idx++] = p.z.toFloat()
                pointCloudData[idx++] = cloud.r
                pointCloudData[idx++] = cloud.g
                pointCloudData[idx++] = cloud.b
                pointCloudData[idx++] = cloud.alpha
            }
        }
        pointCloudBuffer.clear()
        pointCloudBuffer.put(pointCloudData, 0, idx)
        pointCloudBuffer.position(0)
        return idx / FLOATS_PER_VERTEX
    }

    private fun fillDynamicRibbons(state: SceneState, eyePos: Vec3): Int {
        var idx = 0
        val distScale = (eyePos.norm() / 4.2).coerceIn(0.6, 2.2)

        fun putVertex(p: Vec3, r: Float, g: Float, b: Float, a: Float = 1f) {
            if (idx + FLOATS_PER_VERTEX > MAX_DYNAMIC_FLOATS) return
            dynamicTriData[idx++] = p.x.toFloat()
            dynamicTriData[idx++] = p.y.toFloat()
            dynamicTriData[idx++] = p.z.toFloat()
            dynamicTriData[idx++] = r
            dynamicTriData[idx++] = g
            dynamicTriData[idx++] = b
            dynamicTriData[idx++] = a
        }

        fun putRibbon(a: Vec3, b: Vec3, halfWidth: Double, r: Float, g: Float, bl: Float, alpha: Float = 1f) {
            if (idx + 6 * FLOATS_PER_VERTEX > MAX_DYNAMIC_FLOATS) return
            val dir = b - a
            if (dir.normSq() < 1e-10) return
            val mid = (a + b) * 0.5
            val toEye = eyePos - mid
            var side = dir cross toEye
            if (side.normSq() < 1e-10) {
                side = dir cross if (abs(dir.z) < 0.9) Vec3.UNIT_Z else Vec3.UNIT_X
            }
            val offset = side.normalized() * (halfWidth * distScale)
            val a0 = a - offset
            val a1 = a + offset
            val b0 = b - offset
            val b1 = b + offset

            putVertex(a0, r, g, bl, alpha)
            putVertex(b0, r, g, bl, alpha)
            putVertex(b1, r, g, bl, alpha)
            putVertex(a0, r, g, bl, alpha)
            putVertex(b1, r, g, bl, alpha)
            putVertex(a1, r, g, bl, alpha)
        }

        fun putArrow(origin: Vec3, delta: Vec3, halfWidth: Double, r: Float, g: Float, b: Float, a: Float = 1f) {
            val len = delta.norm()
            if (len < 1e-4) return
            val tip = origin + delta
            putRibbon(origin, tip, halfWidth, r, g, b, a)

            val dir = delta / len
            val ref = if (abs(dir.z) < 0.9) Vec3.UNIT_Z else Vec3.UNIT_X
            val u = (dir cross ref).normalized()
            val v = (dir cross u).normalized()
            val headLen = (len * 0.16).coerceIn(0.05, 0.20)
            val headRad = headLen * 0.45
            val base = tip - dir * headLen
            val barbWidth = halfWidth * 0.85

            putRibbon(tip, base + u * headRad, barbWidth, r, g, b, a)
            putRibbon(tip, base - u * headRad, barbWidth, r, g, b, a)
            putRibbon(tip, base + v * headRad, barbWidth, r, g, b, a)
            putRibbon(tip, base - v * headRad, barbWidth, r, g, b, a)
        }

        fun putTriad(rot: SO3, offset: Vec3, axisLen: Double, alpha: Float = 1f) {
            putArrow(offset, rot * Vec3(axisLen, 0.0, 0.0), 0.013, 0.96f, 0.25f, 0.37f, alpha)
            putArrow(offset, rot * Vec3(0.0, axisLen, 0.0), 0.013, 0.13f, 0.77f, 0.37f, alpha)
            putArrow(offset, rot * Vec3(0.0, 0.0, axisLen), 0.013, 0.22f, 0.74f, 0.97f, alpha)
        }

        fun putPhoneWireframe(rot: SO3, offset: Vec3, r: Float, g: Float, b: Float) {
            val hx = PHONE_HX.toDouble()
            val hy = PHONE_HY.toDouble()
            val hz = PHONE_HZ.toDouble()
            wireframeCorners[0] = offset + rot * Vec3(-hx, -hy, hz)
            wireframeCorners[1] = offset + rot * Vec3(hx, -hy, hz)
            wireframeCorners[2] = offset + rot * Vec3(hx, hy, hz)
            wireframeCorners[3] = offset + rot * Vec3(-hx, hy, hz)
            wireframeCorners[4] = offset + rot * Vec3(-hx, -hy, -hz)
            wireframeCorners[5] = offset + rot * Vec3(hx, -hy, -hz)
            wireframeCorners[6] = offset + rot * Vec3(hx, hy, -hz)
            wireframeCorners[7] = offset + rot * Vec3(-hx, hy, -hz)

            for (e in 0 until WIREFRAME_EDGE_A.size) {
                putRibbon(wireframeCorners[WIREFRAME_EDGE_A[e]], wireframeCorners[WIREFRAME_EDGE_B[e]], 0.010, r, g, b, 0.95f)
            }
            // Top-bezel indicator line on screen face (+Z, near +Y)
            val bLeft = offset + rot * Vec3(-0.10, hy - 0.06, hz + 0.006)
            val bRight = offset + rot * Vec3(0.10, hy - 0.06, hz + 0.006)
            putRibbon(bLeft, bRight, 0.012, r, g, b, 1f)
        }

        // Primary body coordinate triad
        if (state.showPrimaryBody) {
            val triadLen = if (state.secondaryBodies.isEmpty()) 1.15 else 0.85
            putTriad(state.bodyRotation, state.primaryOffset, triadLen, 1f)
        }

        // Secondary comparison bodies (colored wireframe + optional triad)
        for (body in state.secondaryBodies) {
            putPhoneWireframe(body.rotation, body.offset, body.wireframeR, body.wireframeG, body.wireframeB)
            if (body.drawAxes) {
                putTriad(body.rotation, body.offset, 0.85, if (body.wireframeOnly) 0.55f else 1f)
            }
        }

        // 3D Polyline Trails (e.g. so(3) rotation-vector trajectory or closed 3-sigma uncertainty ellipses)
        for (trail in state.trails) {
            val pts = trail.points
            if (pts.size >= 2) {
                val n = pts.size
                for (i in 0 until n - 1) {
                    val p0 = pts[i]
                    val p1 = pts[i + 1]
                    // Break cleanly across antipodal jumps on the pi-ball boundary
                    if ((p1 - p0).norm() > trail.breakJumpThreshold) continue
                    val alpha = if (trail.fadeAlongTrail) {
                        0.22f + 0.78f * (i.toFloat() / (n - 1).coerceAtLeast(1))
                    } else {
                        0.95f
                    }
                    putRibbon(p0, p1, 0.011, trail.r, trail.g, trail.b, alpha)
                }
            }
        }

        // Live 3D vector arrows (thickest ribbons for instant visual hierarchy)
        for (sv in state.vectors) {
            val vecWorld = if (sv.inBodyFrame) state.bodyRotation * sv.value else sv.value
            val originWorld = if (sv.inBodyFrame) state.primaryOffset + state.bodyRotation * sv.origin else sv.origin
            putArrow(originWorld, vecWorld, 0.016, sv.r, sv.g, sv.b, 1f)
        }

        dynamicTriBuffer.clear()
        dynamicTriBuffer.put(dynamicTriData, 0, idx)
        dynamicTriBuffer.position(0)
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
            addLine(sphereVerts, c0, s0, 0f, c1, s1, 0f, 0.30f, 0.45f, 0.65f, 0.32f)
            addLine(sphereVerts, c0, 0f, s0, c1, 0f, s1, 0.30f, 0.45f, 0.65f, 0.25f)
            addLine(sphereVerts, 0f, c0, s0, 0f, c1, s1, 0.30f, 0.45f, 0.65f, 0.25f)
        }
        sphereVertexCount = sphereVerts.size / FLOATS_PER_VERTEX
        sphereBuffer = toFloatBuffer(sphereVerts)

        // 3. Subtle World reference triad
        val wAxes = mutableListOf<Float>()
        addLine(wAxes, 0f, 0f, 0f, 1.6f, 0f, 0f, 0.96f, 0.25f, 0.37f, 0.35f)
        addLine(wAxes, 0f, 0f, 0f, 0f, 1.6f, 0f, 0.13f, 0.77f, 0.37f, 0.35f)
        addLine(wAxes, 0f, 0f, 0f, 0f, 0f, 1.6f, 0.22f, 0.74f, 0.97f, 0.35f)
        worldAxesVertexCount = wAxes.size / FLOATS_PER_VERTEX
        worldAxesBuffer = toFloatBuffer(wAxes)

        // 4. Opaque shaded 3D smartphone slab (CCW outward winding, bezel offset well above 24-bit depth LSB)
        val hx = PHONE_HX
        val hy = PHONE_HY
        val hz = PHONE_HZ
        val solid = mutableListOf<Float>()
        addQuad(solid, -hx, -hy, hz, hx, -hy, hz, hx, hy, hz, -hx, hy, hz, 0.18f, 0.27f, 0.42f, 1.0f)
        addQuad(solid, -0.09f, hy - 0.08f, hz + 0.005f, 0.09f, hy - 0.08f, hz + 0.005f, 0.09f, hy - 0.04f, hz + 0.005f, -0.09f, hy - 0.04f, hz + 0.005f, 0.22f, 0.74f, 0.97f, 1.0f)
        addQuad(solid, -hx, hy, -hz, hx, hy, -hz, hx, -hy, -hz, -hx, -hy, -hz, 0.09f, 0.12f, 0.18f, 1.0f)
        addQuad(solid, hx, -hy, -hz, hx, hy, -hz, hx, hy, hz, hx, -hy, hz, 0.25f, 0.33f, 0.46f, 1.0f)
        addQuad(solid, -hx, hy, -hz, -hx, -hy, -hz, -hx, -hy, hz, -hx, hy, hz, 0.20f, 0.28f, 0.40f, 1.0f)
        addQuad(solid, -hx, hy, hz, hx, hy, hz, hx, hy, -hz, -hx, hy, -hz, 0.28f, 0.38f, 0.52f, 1.0f)
        addQuad(solid, -hx, -hy, -hz, hx, -hy, -hz, hx, -hy, hz, -hx, -hy, hz, 0.15f, 0.20f, 0.30f, 1.0f)
        phoneSolidVertexCount = solid.size / FLOATS_PER_VERTEX
        phoneSolidBuffer = toFloatBuffer(solid)

        // 5. Primary wireframe outline around the phone slab
        val edges = mutableListOf<Float>()
        val er = 0.22f
        val eg = 0.74f
        val eb = 0.97f
        addLine(edges, -hx, -hy, hz, hx, -hy, hz, er, eg, eb, 0.90f)
        addLine(edges, hx, -hy, hz, hx, hy, hz, er, eg, eb, 0.90f)
        addLine(edges, hx, hy, hz, -hx, hy, hz, er, eg, eb, 0.90f)
        addLine(edges, -hx, hy, hz, -hx, -hy, hz, er, eg, eb, 0.90f)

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

    private fun uploadStaticVbos() {
        gridVbo = uploadVbo(gridBuffer)
        sphereVbo = uploadVbo(sphereBuffer)
        worldAxesVbo = uploadVbo(worldAxesBuffer)
        phoneSolidVbo = uploadVbo(phoneSolidBuffer)
        phoneEdgeVbo = uploadVbo(phoneEdgeBuffer)
    }

    private fun uploadVbo(buffer: FloatBuffer?): Int {
        if (buffer == null) return 0
        val ids = IntArray(1)
        GLES30.glGenBuffers(1, ids, 0)
        val vbo = ids[0]
        if (vbo == 0) return 0
        buffer.position(0)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vbo)
        GLES30.glBufferData(
            GLES30.GL_ARRAY_BUFFER,
            buffer.capacity() * 4,
            buffer,
            GLES30.GL_STATIC_DRAW
        )
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
        return vbo
    }

    private fun drawVbo(vboId: Int, vertexCount: Int, mode: Int) {
        val stride = FLOATS_PER_VERTEX * 4
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, vboId)
        GLES30.glEnableVertexAttribArray(0)
        GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, stride, 0)
        GLES30.glEnableVertexAttribArray(1)
        GLES30.glVertexAttribPointer(1, 4, GLES30.GL_FLOAT, false, stride, 3 * 4)

        GLES30.glDrawArrays(mode, 0, vertexCount)

        GLES30.glDisableVertexAttribArray(0)
        GLES30.glDisableVertexAttribArray(1)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
    }

    private fun drawBuffer(buffer: FloatBuffer, vertexCount: Int, mode: Int) {
        val stride = FLOATS_PER_VERTEX * 4
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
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

    private fun writeOpenGl4x4(rot: SO3, offset: Vec3, out: FloatArray) {
        val m = rot.matrix
        out[0] = m.m00.toFloat(); out[1] = m.m10.toFloat(); out[2] = m.m20.toFloat(); out[3] = 0f
        out[4] = m.m01.toFloat(); out[5] = m.m11.toFloat(); out[6] = m.m21.toFloat(); out[7] = 0f
        out[8] = m.m02.toFloat(); out[9] = m.m12.toFloat(); out[10] = m.m22.toFloat(); out[11] = 0f
        out[12] = offset.x.toFloat(); out[13] = offset.y.toFloat(); out[14] = offset.z.toFloat(); out[15] = 1f
    }

    private fun checkGlError(tag: String) {
        if (!BuildConfig.DEBUG) return
        var err = GLES30.glGetError()
        while (err != GLES30.GL_NO_ERROR) {
            CrashStore.logError("OpenGL", "GL error 0x${err.toString(16)} at $tag")
            err = GLES30.glGetError()
        }
    }

    private fun buildProgram(vsSrc: String, fsSrc: String): Int {
        val vs = compileShader(GLES30.GL_VERTEX_SHADER, vsSrc)
        val fs = compileShader(GLES30.GL_FRAGMENT_SHADER, fsSrc)
        if (vs == 0 || fs == 0) {
            if (vs != 0) GLES30.glDeleteShader(vs)
            if (fs != 0) GLES30.glDeleteShader(fs)
            return 0
        }

        val program = GLES30.glCreateProgram()
        GLES30.glAttachShader(program, vs)
        GLES30.glAttachShader(program, fs)
        GLES30.glLinkProgram(program)

        val linkStatus = IntArray(1)
        GLES30.glGetProgramiv(program, GLES30.GL_LINK_STATUS, linkStatus, 0)
        GLES30.glDeleteShader(vs)
        GLES30.glDeleteShader(fs)
        if (linkStatus[0] == 0) {
            val log = GLES30.glGetProgramInfoLog(program)
            CrashStore.logError("OpenGL", "Program link failed: $log")
            GLES30.glDeleteProgram(program)
            return 0
        }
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
        private const val PHONE_HX = 0.24f
        private const val PHONE_HY = 0.50f
        private const val PHONE_HZ = 0.035f
        private const val FLOATS_PER_VERTEX = 7 // x, y, z, r, g, b, a
        private const val MAX_DYNAMIC_FLOATS = 24576 * FLOATS_PER_VERTEX
        private const val MAX_POINT_FLOATS = 3000 * FLOATS_PER_VERTEX

        private val WIREFRAME_EDGE_A = intArrayOf(0, 1, 2, 3, 4, 5, 6, 7, 0, 1, 2, 3)
        private val WIREFRAME_EDGE_B = intArrayOf(1, 2, 3, 0, 5, 6, 7, 4, 4, 5, 6, 7)

        private const val VERTEX_SHADER = """#version 300 es
            layout(location = 0) in vec3 aPos;
            layout(location = 1) in vec4 aColor;
            uniform mat4 uMvp;
            uniform float uPointSize;
            out vec4 vColor;
            void main() {
                gl_Position = uMvp * vec4(aPos, 1.0);
                gl_PointSize = uPointSize;
                vColor = aColor;
            }
        """

        private const val FRAGMENT_SHADER = """#version 300 es
            precision mediump float;
            uniform int uIsPoint;
            in vec4 vColor;
            out vec4 fragColor;
            void main() {
                if (uIsPoint == 1) {
                    vec2 d = gl_PointCoord - vec2(0.5);
                    if (dot(d, d) > 0.25) discard;
                }
                fragColor = vColor;
            }
        """
    }
}
