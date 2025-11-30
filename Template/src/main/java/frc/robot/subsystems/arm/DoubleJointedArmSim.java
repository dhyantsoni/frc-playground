package frc.robot.subsystems.arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;

/**
 * A physics simulation for a Double Jointed Arm (2 Degrees of Freedom).
 * * <p>This class simulates the dynamics of a double pendulum system with DC motors
 * attached to each joint. It accounts for gravity, inertial coupling between links,
 * centripetal/Coriolis forces, and gearbox mechanics.
 * * <p>The coordinate system assumes:
 * <ul>
 * <li>0 radians is horizontal (parallel to ground).</li>
 * <li>Positive theta is rotating upward (counter-clockwise).</li>
 * <li>The Elbow angle is relative to the Shoulder link, not the ground.</li>
 * </ul>
 */
public class DoubleJointedArmSim {
    
    // --- Configuration Constants ---
    private final DCMotor m_shoulderGearbox;
    private final double m_shoulderGearing;
    private final double m_shoulderLength; // meters
    private final double m_shoulderMass;   // kg
    private final double m_shoulderMOI;    // kg * m^2 (Moment of Inertia)
    private final double m_shoulderMinAngle; // radians
    private final double m_shoulderMaxAngle; // radians

    private final DCMotor m_elbowGearbox;
    private final double m_elbowGearing;
    private final double m_elbowLength;    // meters
    private final double m_elbowMass;      // kg
    private final double m_elbowMOI;       // kg * m^2
    private final double m_elbowMinAngle;    // radians
    private final double m_elbowMaxAngle;    // radians

    private final boolean m_simulateGravity;
    
    // Assumes Center of Mass (COM) is at the midpoint of each link (L/2)
    // If your arm is weighted differently, you can adjust the physics equations or these vars.
    private final double m_r1; // Dist to shoulder COM
    private final double m_r2; // Dist to elbow COM

    // --- State Variables ---
    // State Vector: [theta1, theta2, omega1, omega2]
    // theta1: Shoulder Angle (rad), relative to ground
    // theta2: Elbow Angle (rad), relative to shoulder link
    private double m_theta1 = 0.0;
    private double m_theta2 = 0.0;
    private double m_omega1 = 0.0;
    private double m_omega2 = 0.0;

    // Inputs
    private double m_shoulderAppliedVolts = 0.0;
    private double m_elbowAppliedVolts = 0.0;

    /**
     * Creates a new DoubleJointedArmSim.
     *
     * @param shoulderGearbox   The motor(s) on the shoulder.
     * @param shoulderGearing   The reduction of the shoulder (output / input). >1 for reduction.
     * @param shoulderLength    The length of the shoulder link (meters).
     * @param shoulderMass      The mass of the shoulder link (kg).
     * @param shoulderMOI       The Moment of Inertia of the shoulder link (kg * m^2).
     * @param shoulderMinAngle  The minimum angle of the shoulder (radians).
     * @param shoulderMaxAngle  The maximum angle of the shoulder (radians).
     * @param elbowGearbox      The motor(s) on the elbow.
     * @param elbowGearing      The reduction of the elbow (output / input). >1 for reduction.
     * @param elbowLength       The length of the elbow link (meters).
     * @param elbowMass         The mass of the elbow link (kg).
     * @param elbowMOI          The Moment of Inertia of the elbow link (kg * m^2).
     * @param elbowMinAngle     The minimum angle of the elbow (radians).
     * @param elbowMaxAngle     The maximum angle of the elbow (radians).
     * @param simulateGravity   Whether to include gravity in the simulation.
     */
    public DoubleJointedArmSim(
            DCMotor shoulderGearbox, double shoulderGearing, double shoulderLength, 
            double shoulderMass, double shoulderMOI, double shoulderMinAngle, double shoulderMaxAngle,
            DCMotor elbowGearbox, double elbowGearing, double elbowLength, 
            double elbowMass, double elbowMOI, double elbowMinAngle, double elbowMaxAngle,
            boolean simulateGravity) {
        
        m_shoulderGearbox = shoulderGearbox;
        m_shoulderGearing = shoulderGearing;
        m_shoulderLength = shoulderLength;
        m_shoulderMass = shoulderMass;
        m_shoulderMOI = shoulderMOI;
        m_shoulderMinAngle = shoulderMinAngle;
        m_shoulderMaxAngle = shoulderMaxAngle;

        m_elbowGearbox = elbowGearbox;
        m_elbowGearing = elbowGearing;
        m_elbowLength = elbowLength;
        m_elbowMass = elbowMass;
        m_elbowMOI = elbowMOI;
        m_elbowMinAngle = elbowMinAngle;
        m_elbowMaxAngle = elbowMaxAngle;

        m_simulateGravity = simulateGravity;

        // Assume uniform mass distribution for COM (L/2)
        m_r1 = m_shoulderLength / 2.0;
        m_r2 = m_elbowLength / 2.0;
    }

    /**
     * Sets the inputs to the motors.
     *
     * @param shoulderVolts Voltage applied to shoulder motor (-12V to 12V usually).
     * @param elbowVolts    Voltage applied to elbow motor.
     */
    public void setInput(double shoulderVolts, double elbowVolts) {
        m_shoulderAppliedVolts = shoulderVolts;
        m_elbowAppliedVolts = elbowVolts;
    }

    /**
     * Sets the state of the arm manually.
     *
     * @param theta1 Shoulder angle (rad)
     * @param theta2 Elbow angle (rad)
     * @param omega1 Shoulder velocity (rad/s)
     * @param omega2 Elbow velocity (rad/s)
     */
    public void setState(double theta1, double theta2, double omega1, double omega2) {
        m_theta1 = MathUtil.clamp(theta1, m_shoulderMinAngle, m_shoulderMaxAngle);
        m_theta2 = MathUtil.clamp(theta2, m_elbowMinAngle, m_elbowMaxAngle);
        m_omega1 = omega1;
        m_omega2 = omega2;
    }

    /**
     * Updates the simulation by a given time step.
     * Uses RK4 integration for stability.
     *
     * @param dtSeconds The time step to advance (usually 0.020 for 20ms).
     */
    public void update(double dtSeconds) {
        // Runge-Kutta 4 Integration
        // State y = [t1, t2, w1, w2]
        
        // k1
        double[] k1 = derivative(m_theta1, m_theta2, m_omega1, m_omega2);
        
        // k2
        double[] k2 = derivative(
            m_theta1 + 0.5 * dtSeconds * k1[0],
            m_theta2 + 0.5 * dtSeconds * k1[1],
            m_omega1 + 0.5 * dtSeconds * k1[2],
            m_omega2 + 0.5 * dtSeconds * k1[3]
        );
        
        // k3
        double[] k3 = derivative(
            m_theta1 + 0.5 * dtSeconds * k2[0],
            m_theta2 + 0.5 * dtSeconds * k2[1],
            m_omega1 + 0.5 * dtSeconds * k2[2],
            m_omega2 + 0.5 * dtSeconds * k2[3]
        );
        
        // k4
        double[] k4 = derivative(
            m_theta1 + dtSeconds * k3[0],
            m_theta2 + dtSeconds * k3[1],
            m_omega1 + dtSeconds * k3[2],
            m_omega2 + dtSeconds * k3[3]
        );

        // Update state
        m_theta1 += (dtSeconds / 6.0) * (k1[0] + 2*k2[0] + 2*k3[0] + k4[0]);
        m_theta2 += (dtSeconds / 6.0) * (k1[1] + 2*k2[1] + 2*k3[1] + k4[1]);
        m_omega1 += (dtSeconds / 6.0) * (k1[2] + 2*k2[2] + 2*k3[2] + k4[2]);
        m_omega2 += (dtSeconds / 6.0) * (k1[3] + 2*k2[3] + 2*k3[3] + k4[3]);

        // Handle Hard Limits (Hard stops)
        if (m_theta1 < m_shoulderMinAngle) {
            m_theta1 = m_shoulderMinAngle;
            m_omega1 = Math.max(m_omega1, 0); // Can only move positive
        } else if (m_theta1 > m_shoulderMaxAngle) {
            m_theta1 = m_shoulderMaxAngle;
            m_omega1 = Math.min(m_omega1, 0); // Can only move negative
        }

        if (m_theta2 < m_elbowMinAngle) {
            m_theta2 = m_elbowMinAngle;
            m_omega2 = Math.max(m_omega2, 0);
        } else if (m_theta2 > m_elbowMaxAngle) {
            m_theta2 = m_elbowMaxAngle;
            m_omega2 = Math.min(m_omega2, 0);
        }
    }

    /**
     * Calculates the derivative of the state vector [dTheta1, dTheta2, dOmega1, dOmega2].
     * This solves the dynamics equation: M(q) * q_dd + C(q, q_d) * q_d + G(q) = Tau
     */
    private double[] derivative(double t1, double t2, double w1, double w2) {
        // --- 1. Motor Torques ---
        // Calculate torque available at the motor shaft (before gearing), then scale by gearing
        // V = IR + w/Kv  ->  I = (V - w/Kv)/R
        // Torque = I * Kt
        
        // Motor speed in rad/s at the motor itself
        double motorSpeed1 = w1 * m_shoulderGearing;
        double motorSpeed2 = w2 * m_elbowGearing;

        double current1 = m_shoulderGearbox.getCurrent(motorSpeed1, m_shoulderAppliedVolts);
        double current2 = m_elbowGearbox.getCurrent(motorSpeed2, m_elbowAppliedVolts);

        // Torque applied to the joints (after gearbox)
        double tau1 = m_shoulderGearbox.getTorque(current1) * m_shoulderGearing;
        double tau2 = m_elbowGearbox.getTorque(current2) * m_elbowGearing;

        // --- 2. Lagrangian Dynamics ---
        
        // Constants for cleaner math
        double m1 = m_shoulderMass;
        double m2 = m_elbowMass;
        double l1 = m_shoulderLength;
        // r1, r2 defined in constructor (COM distances)
        double I1 = m_shoulderMOI; // About pivot/COM? Standard WPILib assumes about pivot usually.
                                   // However, rigorous dynamics usually split I_cm and m*r^2.
                                   // We will assume the passed MOI is the Total Inertia about the pivot 
                                   // if it were isolated.
                                   // For the coupled terms, we need specific mass terms.
        
        // Let's refine the Mass Matrix M(q) calculation using standard 2-link rigid body dynamics.
        // We need the MOI about the Center of Mass (I_cm) for the dynamics formulas.
        // Parallel Axis Theorem: I_pivot = I_cm + m*r^2  => I_cm = I_pivot - m*r^2
        double I1_cm = m_shoulderMOI - m1 * m_r1 * m_r1;
        double I2_cm = m_elbowMOI - m2 * m_r2 * m_r2;

        double c2 = Math.cos(t2);
        double s2 = Math.sin(t2);
        double s1 = Math.sin(t1);
        double c12 = Math.cos(t1 + t2);
        double g = m_simulateGravity ? 9.81 : 0.0;

        // Mass Matrix M elements
        // M11 = I1 + I2 + m2*l1^2 + 2*m2*l1*r2*cos(theta2) (Using I about pivots directly helps, but careful with coupling)
        // Let's stick to the explicit form derived from Kinetic Energy T = 0.5 * q_d' * M * q_d
        
        // Term 1: Shoulder Link Inertia at pivot
        // Term 2: Elbow Link Inertia (complex due to moving pivot)
        // M11 = I1_pivot + I2_pivot + m2 * l1^2 + 2 * m2 * l1 * r2 * c2 ??? No, be careful.
        // Correct Standard Form:
        double M11 = m1*m_r1*m_r1 + I1_cm + m2*(l1*l1 + m_r2*m_r2 + 2*l1*m_r2*c2) + I2_cm;
        double M12 = m2*(m_r2*m_r2 + l1*m_r2*c2) + I2_cm;
        double M21 = M12;
        double M22 = m2*m_r2*m_r2 + I2_cm;

        // Coriolis & Centrifugal Vector C(q, q_d) * q_d
        // h = m2 * l1 * r2 * sin(theta2)
        double h = m2 * l1 * m_r2 * s2;
        
        // C matrix elements derived:
        // C11 = -h * w2
        // C12 = -h * (w1 + w2)
        // C21 = h * w1
        // C22 = 0
        
        // Vector term C * q_d
        double C1 = -h * w2 * w1 - h * (w1 + w2) * w2;
        double C2 = h * w1 * w1;

        // Gravity Vector G(q)
        // PE = m1*g*r1*sin(t1) + m2*g*(l1*sin(t1) + r2*sin(t1+t2))
        // G = [dPE/dt1, dPE/dt2]
        double G1 = (m1 * m_r1 + m2 * l1) * g * Math.cos(t1) + m2 * m_r2 * g * c12;
        double G2 = m2 * m_r2 * g * c12;
        
        // Damping/Friction (Optional simplified viscous friction)
        double damping = 0.1; 
        double fric1 = damping * w1;
        double fric2 = damping * w2;

        // Equation: M * q_dd + C_term + G + Fric = Tau
        // M * q_dd = Tau - C_term - G - Fric
        // let RHS = Tau - C_term - G - Fric
        double rhs1 = tau1 - C1 - G1 - fric1;
        double rhs2 = tau2 - C2 - G2 - fric2;

        // Solve for q_dd using M^-1 * RHS
        // Determinant of M
        double det = M11 * M22 - M12 * M21;
        
        // Inverse M
        // [ M22  -M12 ]
        // [ -M21  M11 ] * (1/det)

        double acc1 = (M22 * rhs1 - M12 * rhs2) / det;
        double acc2 = (-M21 * rhs1 + M11 * rhs2) / det;

        // Return derivatives [dTheta1, dTheta2, dOmega1, dOmega2]
        return new double[] { w1, w2, acc1, acc2 };
    }

    // --- Getters ---

    public double getShoulderAngle() {
        return m_theta1;
    }

    public double getElbowAngle() {
        return m_theta2;
    }

    public double getShoulderVelocity() {
        return m_omega1;
    }

    public double getElbowVelocity() {
        return m_omega2;
    }
    
    public double getShoulderCurrentDraw() {
         double motorSpeed = m_omega1 * m_shoulderGearing;
         return m_shoulderGearbox.getCurrent(motorSpeed, m_shoulderAppliedVolts);
    }
    
    public double getElbowCurrentDraw() {
         double motorSpeed = m_omega2 * m_elbowGearing;
         return m_elbowGearbox.getCurrent(motorSpeed, m_elbowAppliedVolts);
    }
}