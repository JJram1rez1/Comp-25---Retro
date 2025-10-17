package frc.lib.mech;

    /** This class contains all constants for the elevator mechanism
     * <P>
     *  Statically import this class into the relevant subsystems/implementations
     * <P>
     * BearTecs 4610
     */
public class ElevatorConstants {
    
        // CAN ID's
    public static final int kLeftMotorID = 40;
    public static final int kRightMotorID = 41;

        // Encoder ID's
    public static final int kEncoder_A = 0;
    public static final int kEncoder_B = 1;

        // Gear Contants
    public static final double kGearRatio = 1;

        // Feedback and Feedforward Constants
    public static final double kP = 1; // Proportional gain
    public static final double kI = 0; // Integral gain
    public static final double kD = 0; // Derivative gain
    public static final double kS = 0; // Stator feedforward
    public static final double kV = 0; // Voltage feedforward
    public static final double kA = 0; // Amperage feedforward  
    public static final double kG = 0; // Gravitational feedforward

    public static final double kMaxVel = 1; // Velocity Constant
    public static final double kMaxAccel = 1; // Accel Constant 
    //TODO Derive Constants

    public static final boolean kBrakeMode = true; // Motor Coast Mode

    public static final boolean kStatorLimit = true; // Stator Limit Enabled
    public static final int kStatorCurrentLimit = 40; // Limit Amperage @ 40 Amps
    public static final boolean kSupplyLimit = false; // Supply Limit Disabled
    public static final int kSupplyCurrentLimit = 40; // Limit Amperage @ 40 Amps

    public static final double kChainLenght = 1; // Total Lenght of Chain 

    public static final double kMinHeight = 0.1; // Minima Constant
    public static final double kMaxHeight = 0.8; // Maxima Constant
}