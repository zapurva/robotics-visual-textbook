package com.robotics.textbook.ui.chapters

import com.robotics.textbook.ui.components.CalloutKind
import com.robotics.textbook.ui.components.DerivationStep
import com.robotics.textbook.ui.components.NotationItem
import com.robotics.textbook.ui.components.SelfCheckQuestion
import com.robotics.textbook.ui.components.TextbookBlock
import com.robotics.textbook.ui.components.TextbookChapter

val CHAPTER_1_TEXTBOOK = TextbookChapter(
    number = 1,
    title = "Sensor Physics & Coordinate Frames",
    subtitle = "How smartphones measure inertial motion and magnetic fields—and why coordinate frame discipline is the bedrock of robotics state estimation.",
    prerequisites = "Linear algebra (vectors, orthogonal matrices, cross products) and introductory Newtonian mechanics.",
    notation = listOf(
        NotationItem("""\{B\}""", "Right-handed Android **Body frame** fixed to the phone (+X right, +Y top, +Z out of screen)."),
        NotationItem("""\{W\}""", "Right-handed **World (ENU) frame** fixed to Earth (+X East, +Y North, +Z Up)."),
        NotationItem("""R_{WB} \in SO(3)""", "Rotation matrix mapping vectors expressed in \\(\\{B\\}\\) into \\(\\{W\\}\\): \\(\\mathbf{v}_W = R_{WB}\\mathbf{v}_B\\)."),
        NotationItem("""\mathbf{f}_B""", "Accelerometer **specific force** measured in \\(\\{B\\}\\) (\\(\\text{m/s}^2\\))."),
        NotationItem("""\boldsymbol{\omega}_B""", "Gyroscope **angular velocity** of \\(\\{B\\}\\) relative to \\(\\{W\\}\\), expressed in \\(\\{B\\}\\) (\\(\\text{rad/s}\\))."),
        NotationItem("""\mathbf{B}_B""", "Magnetometer **magnetic flux density** expressed in \\(\\{B\\}\\) (\\(\\mu\\text{T}\\)).")
    ),
    blocks = listOf(
        // 1.1
        TextbookBlock.Heading("1.1", "Reference Frames & Active vs. Passive Rotations"),
        TextbookBlock.Prose(
            """A physical vector—such as the pull of gravity or the Earth's magnetic field—exists in 3D space independently of any coordinate system. However, the moment a sensor reports three floating-point numbers \((v_x, v_y, v_z)\), those numbers only have meaning **with respect to a chosen orthonormal basis** (a coordinate frame).

Following Joan Solà's convention, keep the two interpretations of a rotation matrix \(R \in SO(3)\) crystal clear:
• **Passive transformation (frame change):** The physical vector stays fixed in space while we express its coordinates in a different frame: \(\mathbf{v}_W = R_{WB}\,\mathbf{v}_B\).
• **Active rotation (physical motion):** The coordinate frame stays fixed while \(R\) physically rotates a vector to a new direction in the same frame: \(\mathbf{v}' = R\,\mathbf{v}\).

Both use the exact same \(3\times 3\) matrix \(R \in SO(3)\), and throughout this textbook we enforce a strict passive subscript rule: **adjacent subscripts cancel** when transforming a vector between frames."""
        ),
        TextbookBlock.Equation(
            latex = """\mathbf{v}_W = R_{WB}\,\mathbf{v}_B, \qquad \mathbf{v}_B = R_{BW}\,\mathbf{v}_W = R_{WB}^\top \mathbf{v}_W""",
            caption = """Transforming the same physical vector between Body \(\{B\}\) and World \(\{W\}\) coordinates. Notice how \(B\) cancels with \(B\) in \(R_{WB}\,\mathbf{v}_B\)."""
        ),
        TextbookBlock.Prose(
            """Geometrically, the three columns of \(R_{WB}\) are simply the body frame's unit basis vectors \(\hat{\mathbf{x}}_B, \hat{\mathbf{y}}_B, \hat{\mathbf{z}}_B\) written in world coordinates:"""
        ),
        TextbookBlock.Equation(
            latex = """R_{WB} = \begin{bmatrix} \big| & \big| & \big| \\ \hat{\mathbf{x}}_{B,W} & \hat{\mathbf{y}}_{B,W} & \hat{\mathbf{z}}_{B,W} \\ \big| & \big| & \big| \end{bmatrix}""",
            caption = "Column interpretation of a rotation matrix: each column tells you where a body axis points in the world."
        ),
        TextbookBlock.Derivation(
            title = """Why the inverse transformation is simply the transpose \(R_{WB}^\top\)""",
            steps = listOf(
                DerivationStep(
                    prose = """Express a physical vector \(\mathbf{v}\) as a linear combination of the body basis vectors \(\{\hat{\mathbf{x}}_B, \hat{\mathbf{y}}_B, \hat{\mathbf{z}}_B\}\) using its body components \((v_{B,x}, v_{B,y}, v_{B,z})\):""",
                    equationLatex = """\mathbf{v}_W = v_{B,x}\hat{\mathbf{x}}_{B,W} + v_{B,y}\hat{\mathbf{y}}_{B,W} + v_{B,z}\hat{\mathbf{z}}_{B,W} = R_{WB}\mathbf{v}_B"""
                ),
                DerivationStep(
                    prose = """Because the body axes are mutually perpendicular unit vectors (\(\hat{\mathbf{e}}_i^\top \hat{\mathbf{e}}_j = \delta_{ij}\)), the matrix product \(R_{WB}^\top R_{WB}\) equals the \(3\times 3\) identity matrix \(I\).""" ,
                    equationLatex = """R_{WB}^\top R_{WB} = \begin{bmatrix} \hat{\mathbf{x}}_{B,W}^\top \\ \hat{\mathbf{y}}_{B,W}^\top \\ \hat{\mathbf{z}}_{B,W}^\top \end{bmatrix} \begin{bmatrix} \hat{\mathbf{x}}_{B,W} & \hat{\mathbf{y}}_{B,W} & \hat{\mathbf{z}}_{B,W} \end{bmatrix} = I"""
                ),
                DerivationStep(
                    prose = """Multiplying \(\mathbf{v}_W = R_{WB}\mathbf{v}_B\) on the left by \(R_{WB}^\top\) projects \(\mathbf{v}_W\) onto each body axis, immediately yielding \(\mathbf{v}_B = R_{WB}^\top \mathbf{v}_W\) without ever needing matrix inversion."""
                )
            )
        ),
        TextbookBlock.LabCheckpoint(
            title = "Inspect the Android Body Frame {B}",
            prompt = """Hold your phone upright facing you. In **Body {B}** mode, the phone stays fixed in the viewport with **+X** (red) pointing right, **+Y** (green) toward the top bezel, and **+Z** (blue) coming out of the screen. Tilt the phone slowly and watch how the stationary world vectors (gravity and Earth's magnetic field) appear to rotate *inside* the body frame.""",
            buttonLabel = "Open 3D Lab in Body {B} Mode",
            targetLabKey = "body"
        ),

        // 1.2
        TextbookBlock.Heading("1.2", "MEMS Accelerometers, Specific Force & the Equivalence Principle"),
        TextbookBlock.Prose(
            """A common misconception is that an accelerometer "measures gravity" or "measures acceleration." In reality, a MEMS accelerometer measures **specific force** (also called *proper acceleration*)—the non-gravitational support force per unit mass acting on a microscopic silicon proof mass suspended by tiny springs inside the chip.

This distinction is crucial. When your phone sits motionless on a desk, its world acceleration is \(\mathbf{a}_W = \mathbf{0}\), yet the desk must push **upward** to prevent the phone from falling through the floor. Inside the chip, the springs compress downward to hold the proof mass up—so the accelerometer reports **\(+9.81\text{ m/s}^2\) along \(+Z\)**, pointing *opposite* to gravity!"""
        ),
        TextbookBlock.Equation(
            latex = """\mathbf{f}_B = R_{WB}^\top \left(\mathbf{a}_W - \mathbf{g}_W\right), \qquad \mathbf{g}_W = \begin{bmatrix} 0 \\ 0 \\ -9.81 \end{bmatrix}\text{ m/s}^2""",
            caption = "Ideal accelerometer measurement model in the ENU world frame."
        ),
        TextbookBlock.Derivation(
            title = "Deriving the specific-force equation from Newton's 2nd Law",
            steps = listOf(
                DerivationStep(
                    prose = """Consider the microscopic proof mass \(m\) inside the accelerometer. Only two forces act on it: true gravity \(m\mathbf{g}_W\) and the mechanical spring force \(\mathbf{F}_{\text{spring}, W}\) exerted by the phone's casing.""",
                    equationLatex = """m\,\mathbf{a}_W = \mathbf{F}_{\text{spring}, W} + m\,\mathbf{g}_W"""
                ),
                DerivationStep(
                    prose = """Capacitive plates etched around the proof mass measure its displacement, which by Hooke's law is directly proportional to \(\mathbf{F}_{\text{spring}}\). Dividing by \(m\) defines the **specific force** \(\mathbf{f}_W\):""",
                    equationLatex = """\mathbf{f}_W \triangleq \frac{\mathbf{F}_{\text{spring}, W}}{m} = \mathbf{a}_W - \mathbf{g}_W"""
                ),
                DerivationStep(
                    prose = """Because the capacitive plates are physically attached to the phone body \(\{B\}\), the chip measures the components of \(\mathbf{f}_W\) projected onto the body axes via \(R_{WB}^\top\):""",
                    equationLatex = """\mathbf{f}_B = R_{WB}^\top (\mathbf{a}_W - \mathbf{g}_W)"""
                )
            )
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.INTUITION,
            title = "Einstein's Equivalence Principle in Your Pocket",
            body = """Look closely at \(\mathbf{f}_B = R_{WB}^\top(\mathbf{a}_W - \mathbf{g}_W)\). A phone resting stationary on a \(30^\circ\) ramp (\(\mathbf{a}_W = \mathbf{0}\), tilted \(R_{WB}\)) produces the **exact same** accelerometer reading as a level phone accelerating horizontally at \(g \sin 30^\circ \approx 4.9\text{ m/s}^2\).

No local accelerometer can distinguish gravity from linear acceleration! That fundamental physical ambiguity is why robots cannot rely on accelerometers alone for attitude estimation during dynamic motion—and why we fuse them with gyroscopes in Chapter 5."""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Test World {W} Mode & Horizontal Acceleration",
            prompt = """Switch to **World {W}** mode and rotate the phone gently in your hand: notice how the amber arrow \(R_{WB}\mathbf{f}_B\) stays locked straight up along \(+Z\)! Next, set the phone flat on a table and slide it briskly sideways—watch the amber arrow lean away from vertical even though the phone never tilted. Hit **Pause** mid-slide to inspect it in 3D.""",
            buttonLabel = "Open 3D Lab in World {W} Mode",
            targetLabKey = "world"
        ),

        // 1.3
        TextbookBlock.Heading("1.3", "MEMS Gyroscopes & Body-Frame Angular Velocity"),
        TextbookBlock.Prose(
            """Unlike an accelerometer, a MEMS gyroscope does not measure gravity or any external field. Instead, it drives a tiny silicon resonator into oscillation and detects the **Coriolis force** \(\mathbf{F}_C = -2m(\boldsymbol{\omega}_B \times \mathbf{v}_{\text{osc}})\) induced whenever the chip rotates in inertial space.

The gyroscope outputs the 3D angular velocity vector \(\boldsymbol{\omega}_B = [\omega_x, \omega_y, \omega_z]^\top \in \mathbb{R}^3\) (in \(\text{rad/s}\)) expressed in the **body frame** \(\{B\}\). By the right-hand rule, curling your fingers in the direction of rotation makes your thumb point along \(\boldsymbol{\omega}_B\)."""
        ),
        TextbookBlock.Equation(
            latex = """\dot{R}_{WB} = R_{WB}\,[\boldsymbol{\omega}_B]_\times, \qquad [\boldsymbol{\omega}]_\times \triangleq \begin{bmatrix} 0 & -\omega_z & \omega_y \\ \omega_z & 0 & -\omega_x \\ -\omega_y & \omega_x & 0 \end{bmatrix}""",
            caption = """The hat operator \([\cdot]_\times\) turns a 3D vector into a skew-symmetric matrix so that \([\boldsymbol{\omega}]_\times \mathbf{v} = \boldsymbol{\omega} \times \mathbf{v}\). We derive this equation from first principles in Chapter 2."""
        ),
        TextbookBlock.Callout(
            kind = CalloutKind.HARDWARE,
            title = "Why Gyroscopes Drift Over Time",
            body = """A real MEMS gyroscope obeys \(\tilde{\boldsymbol{\omega}}_B(t) = \boldsymbol{\omega}_B(t) + \mathbf{b}_g(t) + \boldsymbol{\eta}_g(t)\), where \(\mathbf{b}_g(t)\) is a slowly wandering **bias** (typically \(0.001\text{–}0.05\text{ rad/s}\)) and \(\boldsymbol{\eta}_g(t)\) is white rate noise. Integrating \(\tilde{\boldsymbol{\omega}}_B\) over time turns a constant bias into linear orientation drift and integrates white noise into an unbounded **Angle Random Walk**. We characterize both mathematically via Allan variance in Chapter 3."""
        ),

        // 1.4
        TextbookBlock.Heading("1.4", "The 3-Axis Magnetometer, Dip Angle & Distortions"),
        TextbookBlock.Prose(
            """An accelerometer gives you "up" (pitch and roll when stationary), but rotating the phone flat on a table around the vertical \(+Z\) axis leaves \(\mathbf{f}_B = [0, 0, +9.81]^\top\) completely unchanged! Gravity cannot observe **yaw (heading)**.

To anchor heading, smartphones include a 3-axis Hall-effect or magnetoresistive magnetometer that senses Earth's geomagnetic field \(\mathbf{B}_W\) (magnitude typically \(25\text{–}65\,\mu\text{T}\)). Crucially, Earth's field lines do **not** run horizontally—they enter the ground at a latitude-dependent **magnetic inclination (dip angle)** \(I\):"""
        ),
        TextbookBlock.Equation(
            latex = """\mathbf{B}_B = \mathbf{S}_{\text{soft}}\,R_{WB}^\top \mathbf{B}_W + \mathbf{b}_{\text{hard}} + \boldsymbol{\eta}_m""",
            caption = """Real magnetometer model including soft-iron matrix \(\mathbf{S}_{\text{soft}}\) and hard-iron offset \(\mathbf{b}_{\text{hard}}\)."""
        ),
        TextbookBlock.Prose(
            """• **Hard-iron distortion (\(\mathbf{b}_{\text{hard}}\)):** Permanent magnets inside phone speakers, cases, or nearby desks add a constant vector offset in the body frame, shifting the sphere of measurements away from the origin.
• **Soft-iron distortion (\(\mathbf{S}_{\text{soft}}\)):** Ferromagnetic materials (steel beams, laptop chassis, battery shields) warp nearby field lines, stretching the sphere into a tilted 3D ellipsoid.

In Chapter 3, you will wave your phone in a figure-8 to visualize this distorted 3D ellipsoid live and fit \((\mathbf{S}_{\text{soft}}^{-1}, \mathbf{b}_{\text{hard}})\) by least squares."""
        ),
        TextbookBlock.LabCheckpoint(
            title = "Observe Magnetic Dip & Ferromagnetic Distortion",
            prompt = """Open the 3D Lab on the **Mag (μT)** channel. Notice that the purple vector \(\mathbf{B}_B\) does not lie flat in the horizontal plane—it dips significantly! Now move your phone slowly toward a laptop, table leg, or speaker and watch the norm \(\|\mathbf{B}_B\|\) jump well past \(60\,\mu\text{T}\) as the arrow bends off-axis.""",
            buttonLabel = "Open 3D Lab on Magnetometer",
            targetLabKey = "mag"
        )
    ),
    selfChecks = listOf(
        SelfCheckQuestion(
            question = """What does an accelerometer lying flat on the floor of an elevator read when the elevator moves upward at a **constant** \(3\text{ m/s}\), versus when it **accelerates** upward at \(2\text{ m/s}^2\)?""",
            answer = """At constant velocity, \(\mathbf{a}_W = \mathbf{0}\), so \(\mathbf{f}_B = [0, 0, +9.81]^\top\text{ m/s}^2\)—identical to standing still! When accelerating upward at \(a_z = +2\text{ m/s}^2\), \(\mathbf{f}_W = \mathbf{a}_W - \mathbf{g}_W = [0, 0, 2 - (-9.81)]^\top = [0, 0, +11.81]^\top\text{ m/s}^2\)—the floor pushes harder on the phone (and you feel heavier)."""
        ),
        SelfCheckQuestion(
            question = """If you drop your phone from rest (neglecting air drag), what happens to the amber specific-force arrow \(\mathbf{f}_B\) while it is falling?""",
            answer = """During free fall, \(\mathbf{a}_W = \mathbf{g}_W\), so \(\mathbf{f}_B = R_{WB}^\top(\mathbf{g}_W - \mathbf{g}_W) = \mathbf{0}\)! The proof mass and casing accelerate downward together, so the internal springs relax completely and the accelerometer reads **zero**—which is actually how drop-detection algorithms work."""
        ),
        SelfCheckQuestion(
            question = """Even outdoors with zero magnetic distortion, why can't a 3-axis magnetometer alone determine full 3D orientation \(R_{WB}\)?""",
            answer = """A single non-zero 3D vector only supplies **2 independent angular constraints** (the direction of the unit vector on \(S^2\)). Any rotation of the phone *around* the magnetic field line \(\mathbf{B}_W\) leaves \(\mathbf{B}_B = R_{WB}^\top \mathbf{B}_W\) completely invariant! You need at least **two non-collinear** reference vectors (such as gravity \(\mathbf{g}_W\) and magnetic field \(\mathbf{B}_W\)) to uniquely fix all 3 degrees of freedom—which is Wahba's problem in Chapter 4."""
        )
    )
)
