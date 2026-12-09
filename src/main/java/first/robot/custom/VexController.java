package first.robot.custom;

import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.GenericHID.RumbleType;

public class VexController extends MyController {
    private final CommandGenericHID hid;
    private static final double AXIS_DEADBAND = 0.05;

    // Constructor
    public VexController(int port) {
        this.hid = new CommandGenericHID(port);
    }

    public VexController(CommandGenericHID hid) {
        this.hid = hid;
    }

    // Getters for axes (left stick, right stick, triggers, etc.)
    @Override
    public double LeftStickX() {
        return driveCurve(hid.getRawAxis(0));
    }

    @Override
    public double LeftStickY() {
        return -driveCurve(hid.getRawAxis(1));
    }

    @Override
    public double RightStickX() {
        return driveCurve(hid.getRawAxis(2));
    }

    @Override
    public double RightStickY() {
        return -driveCurve(hid.getRawAxis(3));
    }

    // Button getters - Face buttons
    @Override
    public boolean ButtonA() {
        return hid.button(1).getAsBoolean();
    }

    @Override
    public boolean ButtonB() {
        return hid.button(0).getAsBoolean();
    }

    @Override
    public boolean ButtonX() {
        return hid.button(3).getAsBoolean();
    }

    @Override
    public boolean ButtonY() {
        return hid.button(2).getAsBoolean();
    }

    // Shoulder buttons
    @Override
    public boolean LeftBumper() {
        return hid.button(4).getAsBoolean();
    }

    @Override
    public boolean RightBumper() {
        return hid.button(5).getAsBoolean();
    } 
    @Override
    public boolean RightStickButton() {
        throw new IllegalArgumentException("Right Stick Button does not exist on this controller");
    } 
    @Override
    public boolean LeftStickButton() {
        throw new IllegalArgumentException("Left Stick Button does not exist on this controller");
    }

    @Override
    public double LeftTrigger() {
        return hid.button(6).getAsBoolean() ? 1 : 0;
    }

    @Override
    public double RightTrigger() {
        return hid.button(7).getAsBoolean() ? 1 : 0;
    }

    // Directional buttons
    @Override
    public boolean ButtonUp() {
        return hid.button(12).getAsBoolean();
    }

    @Override
    public boolean ButtonDown() {
        return hid.button(13).getAsBoolean();
    }

    @Override
    public boolean ButtonLeft() {
        return hid.button(14).getAsBoolean();
    }

    @Override
    public boolean ButtonRight() {
        return hid.button(15).getAsBoolean();
    }


  

    // Utility
    public CommandGenericHID getHID() {
        return hid;
    }

    public boolean isConnected() {
        return hid.isConnected();
    }

    public void setRumble(RumbleType type, double value) {
        hid.setRumble(type, value);
    }

    private static double driveCurve(double value) {
        if (Math.abs(value) < AXIS_DEADBAND) {
            return 0.0;
        }

        double scaledValue = (Math.abs(value) - AXIS_DEADBAND) / (1.0 - AXIS_DEADBAND);
        double curvedValue = Math.pow(scaledValue,2);
        return Math.copySign(curvedValue, value);
    }
}
