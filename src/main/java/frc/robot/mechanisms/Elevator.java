package frc.robot.mechanisms;

import frc.lib.TelemetryManager;
import edu.wpi.first.networktables.NetworkTable;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.mech.ElevatorConstants;

@Logged(name = "Elevator")
public class Elevator extends SubsystemBase{
    
        /*  Feedforward loop for the elevator motors */
    private final ElevatorFeedforward m_Feedforward = new ElevatorFeedforward(
        ElevatorConstants.kS,
        ElevatorConstants.kG,
        ElevatorConstants.kV,
        ElevatorConstants.kA);

        /* PID control configurator */
    private final Slot0Configs m_Slot0;

        /* Motor Instantiation */
    private final TalonFX m_LeftMotor;
    private final TalonFX m_RightMotor;

    private final DCMotor m_MotorGearboxSim;

        /* Motor Configurator */
    private final TalonFXConfiguration m_MotorConfigs;

        /* Current Limit Configurator */
    private final CurrentLimitsConfigs m_CurrentLimiter;

        /* Motor-Integrated Encoder Control */
    private final PositionVoltage m_PositionReq;
    private final VelocityVoltage m_VelocityReq;
    private final StatusSignal<Angle> m_PositionSignal;
    private final StatusSignal<AngularVelocity> m_VelocitySignal;
    private final StatusSignal<Voltage> m_VoltageSignal;
    private final StatusSignal<Current> m_StatorCurrentSignal;
    private final StatusSignal<Temperature> m_TemperatureSignal;

        /* External Encoder Control */
    //private final Encoder m_SprocketEncoder;

        /* Elevator Sim */
    private final ElevatorSim m_ElevatorSim;

        /* Mechanism Telemetry */
    private final NetworkTable m_ElevatorTelemetry;
        /** Creates a new Elevator */
        public Elevator() {
            
            /* Motor Config + Instantiation */
        m_LeftMotor = new TalonFX(ElevatorConstants.kLeftMotorID);
        m_RightMotor = new TalonFX(ElevatorConstants.kRightMotorID);
        m_MotorConfigs = new TalonFXConfiguration();
        m_RightMotor.setControl(new Follower(ElevatorConstants.kLeftMotorID, false));

            /* PID feedback Configuration */
        m_Slot0 = m_MotorConfigs.Slot0;
            m_Slot0.kP = ElevatorConstants.kP;
            m_Slot0.kI = ElevatorConstants.kI;
            m_Slot0.kD = ElevatorConstants.kD;

            /* Elevator feedforward Configuration */
        m_Slot0.GravityType = GravityTypeValue.Elevator_Static;
            m_Slot0.kS = ElevatorConstants.kS;
            m_Slot0.kV = ElevatorConstants.kV;
            m_Slot0.kA = ElevatorConstants.kA;
            m_Slot0.kG = ElevatorConstants.kG;

            /* Set Current Limits */
        m_CurrentLimiter = m_MotorConfigs.CurrentLimits;
            m_CurrentLimiter.StatorCurrentLimit = ElevatorConstants.kStatorCurrentLimit;
            m_CurrentLimiter.StatorCurrentLimitEnable = ElevatorConstants.kStatorLimit;
            m_CurrentLimiter.SupplyCurrentLimit = ElevatorConstants.kSupplyCurrentLimit;
            m_CurrentLimiter.SupplyCurrentLimitEnable = ElevatorConstants.kSupplyLimit;

            /* Set brake mode */
        m_MotorConfigs.MotorOutput.NeutralMode = ElevatorConstants.kBrakeMode
            ? NeutralModeValue.Brake
            : NeutralModeValue.Coast;

            /* Apply gear ratio */
        m_MotorConfigs.Feedback.SensorToMechanismRatio = ElevatorConstants.kGearRatio;

            /* Apply configuration */
        m_LeftMotor.getConfigurator().apply(m_MotorConfigs);

            /* Position + Velocity Setpoints & Instantiation  */
        m_PositionReq = new PositionVoltage(0).withSlot(0);
        m_VelocityReq = new VelocityVoltage(0).withSlot(0);

            /* Get StatusSignals - Published to logger */
        m_PositionSignal = m_LeftMotor.getPosition();
        m_VelocitySignal = m_LeftMotor.getVelocity();
        m_VoltageSignal = m_LeftMotor.getMotorVoltage();
        m_StatorCurrentSignal = m_LeftMotor.getStatorCurrent();
        m_TemperatureSignal = m_LeftMotor.getDeviceTemp();

            /* Reset Encoder Position */
        m_LeftMotor.setPosition(0);

        m_MotorGearboxSim = DCMotor.getKrakenX60(2);

        m_ElevatorSim = new ElevatorSim(
            m_MotorGearboxSim,
            ElevatorConstants.kGearRatio,
            0.1,
            ElevatorConstants.kChainLenght,
            ElevatorConstants.kMinHeight,
            ElevatorConstants.kMaxHeight,
            true,
            0);

        m_ElevatorTelemetry = TelemetryManager.getTable("Elevator");

        TelemetryManager.registerMechanism2d("Elevator", 60 , 100);
        TelemetryManager.addLigament2d("Elevator", "Carriage", 10, 90);


    }

    @Override
    public void periodic() {
        BaseStatusSignal.refreshAll(
            m_PositionSignal,
            m_VelocitySignal,
            m_VoltageSignal,
            m_StatorCurrentSignal,
            m_TemperatureSignal
        );
        telemetrize();
    }

    @Override
    public void simulationPeriodic() {

        double m_PositionToRotations = (1 / (2.0 * Math.PI * ElevatorConstants.kChainLenght));


        m_ElevatorSim.setInput(m_MotorGearboxSim.getVoltage(m_MotorGearboxSim.getTorque(m_ElevatorSim.getCurrentDrawAmps()), m_ElevatorSim.getVelocityMetersPerSecond() * m_PositionToRotations * 2 * Math.PI));
        m_ElevatorSim.update(0.020);

        double motorPosition = 
            m_ElevatorSim.getPositionMeters() * m_PositionToRotations;
        double motorVelocity =
            m_ElevatorSim.getVelocityMetersPerSecond() * m_PositionToRotations;

        m_LeftMotor.getSimState().setRawRotorPosition(motorPosition);
        m_LeftMotor.getSimState().setRotorVelocity(motorVelocity);
    }

    public void telemetrize() {
        TelemetryManager.publish("Elevator", "PositionRotation", getPosition());
        TelemetryManager.publish("Elevator", "VelocityRotationsPerSecond", getVelocity());
        TelemetryManager.publish("Elevator", "Voltage", getVoltage());
        TelemetryManager.publish("Elevator", "CurrentAmps", getCurrent());
        TelemetryManager.publish("Elevator", "Temperature", getTemperature());
        TelemetryManager.publish("Elevator", "HeightMeters", getPosition() * (2.0 * Math.PI * ElevatorConstants.kChainLenght));

        TelemetryManager.updateLigament2d("Elevator", "Carriage", 10 + getPosition() * (2.0 * Math.PI * ElevatorConstants.kChainLenght) * 50, 90);
    }

    /**
     * Gets the current position in terms of rotations
     * @return Postition in Rotations
     */
    @Logged(name = "Pos / Rotations")
    public double getPosition() {
        return m_PositionSignal.getValueAsDouble();
    }

    /**
     * Gets the current velocity in terms of rotations per second
     * @return Velocity in rotations per second
     */
    @Logged(name = "Velocity")
    public double getVelocity() {
        return m_VelocitySignal.getValueAsDouble();
    }

    /**
     * Gets the current applied voltage
     * @return Applied voltage
     */
    @Logged(name = "Voltage")
    public double getVoltage() {
        return m_VoltageSignal.getValueAsDouble();
    }

    /**
     * Gets current motor current
     * @return Motor current in Amps
     */
    @Logged(name = "Current -> Amps")
    public double getCurrent() {
        return m_StatorCurrentSignal.getValueAsDouble();
    }

    /**
     * Gets the current motor temperature
     * @return Motor temperature in Celsius
     */
    @Logged(name = "Temperature")
    public double getTemperature() {
        return m_TemperatureSignal.getValueAsDouble();
    }

    /**
     * Set elevator position
     * @param position The target position in meters
     */
    public void setPosition(double position) {
        setPosition(position, 0);
    }

    /**
     * Set elevator position with acceleration
     * @param position The target position in meters
     * @param acceleration
     */
    public void setPosition(double position, double acceleration) {

        double positionRotations = position / (2.0 * Math.PI * ElevatorConstants.kChainLenght);

        double ffVolts = m_Feedforward.calculate(getVelocity(), acceleration);
        m_LeftMotor.setControl(m_PositionReq.withPosition(positionRotations));
    }

    /**
     * Set elevator velocity
     * @param velocity The target velocity in meters per second
     */
    public void setVelocity(double velocity) {
        setVelocity(velocity, 0);
    }

    /**
     * Set elevator velocity with acceleration
     * @param velocity The target velocity in meters per second
     * @param acceleration The acceleration in meters per second squared
     */
    public void setVelocity(double velocity, double acceleration) {

        double velocityRotation = velocity / (2.0 * Math.PI * ElevatorConstants.kChainLenght);

        double ffVolts = m_Feedforward.calculate(getVelocity(), acceleration);
        m_LeftMotor.setControl(m_VelocityReq.withVelocity(velocityRotation));
    }

    /**
     * Set motor voltage directly
     * @param voltage The voltage to apply
     */
    public void setVoltage(double voltage) {
        m_LeftMotor.setVoltage(voltage);
    }

    /**
     * Get the elevator simulation for testing
     * @return The elevator simulation model
     */
    public ElevatorSim getSimulation() {
        return m_ElevatorSim;
    }

    public double getMinHeightmeters() {
        return ElevatorConstants.kMinHeight;
    }

    public double getMaxHeightMeters() {
        return ElevatorConstants.kMaxHeight;
    }

    /**
     * Creates a command to set the elevator to a specific height.
     * @param heightMeters The target height in meters
     * @return A command that sets the elevator to the specified height
     */
    public Command setHeightCommand(double heightMeters) {
        return runOnce(() -> setPosition(heightMeters));
    }

    /**
     * Creates a command to move the elecator to a specific height with a profile
     * @param heightMeters The target height in meters
     * @return A command that moves the elevator to the specified height
     */
    public Command moveToHeightCommand(double heightMeters) {
        return run( () -> {
            double currentHeight = getPosition() * (2.0 * Math.PI * ElevatorConstants.kChainLenght);
            double error = heightMeters - currentHeight;
            double velocity = 
                Math.signum(error) * Math.min(Math.abs(error) * 2.0 * Math.PI * ElevatorConstants.kChainLenght, ElevatorConstants.kMaxVel);
            setVelocity(velocity);
        }).until(() -> {
            double currentHeight = getPosition() * (2.0 * Math.PI * ElevatorConstants.kChainLenght);
            return Math.abs(heightMeters - currentHeight) < 0.2;
        });
    }

    /**
     * Creates a command to stop the elevator
     * @return A command that stops the elevator
     */
    public Command stopCommand() {
        return runOnce(() -> setVelocity(0));
    }

    /**
     * Creates a command to move the elevator at a specific velocity
     * @param velocitymetersPerSecond The target velocity in meters per second
     * @return A command that moves the elevator at the specified velocity
     */
    public Command moveAtVelocityCommand(double velocitymetersPerSecond) {
        return run(() -> setVelocity(velocitymetersPerSecond));
    }
}

