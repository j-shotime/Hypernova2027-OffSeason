package first.robot.custom;

public abstract class MyController {
    public abstract boolean ButtonA();
    public abstract boolean ButtonB();
    public abstract boolean ButtonX();
    public abstract boolean ButtonY();
    public abstract boolean ButtonUp();
    public abstract boolean ButtonDown();
    public abstract boolean ButtonRight();
    public abstract boolean ButtonLeft();
    public abstract double LeftStickX();
    public abstract double LeftStickY();
    public abstract double RightStickX();
    public abstract double RightStickY();
    public abstract boolean RightBumper();
    public abstract boolean LeftBumper();
    public abstract double RightTrigger();
    public abstract double LeftTrigger();
    public abstract boolean RightStickButton();
    public abstract boolean LeftStickButton();
    public void testPrintAllValues() 
    {
        System.out.println("=== CONTROLLER DEBUG ===");
        System.out.println("Axes - LeftX: " + LeftStickX() + " LeftY: " + LeftStickY() + " RightX: " + RightStickX() + " RightY: " + RightStickY());
        System.out.println("Buttons:");
        System.out.println("Button A" + ButtonA());
        System.out.println("Button B" + ButtonB());
        System.out.println("Button X" + ButtonX());
        System.out.println("Button Y" + ButtonY());
        System.out.println("Button Up" + ButtonUp());
        System.out.println("Button Down" + ButtonDown());
        System.out.println("Button Left" + ButtonLeft());
        System.out.println("Button Right" + ButtonRight());
        System.out.println("Right Bumper" + RightBumper());
        System.out.println("Left Bumper" + LeftBumper());
        System.out.println("Triggers:");
        System.out.println("Left Trigger" + LeftTrigger());
        System.out.println("Right Trigger" + RightTrigger());
    }
}
