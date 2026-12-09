package first.robot.custom;

import org.wpilib.driverstation.XboxController;

public class MyXboxController extends MyController {

    XboxController controller;

    public MyXboxController(int port)
    {
        controller = new XboxController(port);
    }
    @Override
    public boolean ButtonA() {
        return controller.getAButton();
    }

    @Override
    public boolean ButtonB() {
        // TODO Auto-generated method stub
        return controller.getBButton();
    }

    @Override
    public boolean ButtonX() {
        // TODO Auto-generated method stub
        return controller.getXButton();
    }

    @Override
    public boolean ButtonY() {
        // TODO Auto-generated method stub
        return controller.getYButton();
    }

    @Override
    public boolean ButtonUp() {
        // TODO Auto-generated method stub
        return controller.getDpadUpButton();
    }

    @Override
    public boolean ButtonDown() {
        // TODO Auto-generated method stub
        return controller.getDpadDownButton();
    }

    @Override
    public boolean ButtonRight() {
        // TODO Auto-generated method stub
        return controller.getDpadRightButton();
    }

    @Override
    public boolean ButtonLeft() {
        // TODO Auto-generated method stub
        return controller.getDpadLeftButton();
    }

    @Override
    public double LeftStickX() {
        // TODO Auto-generated method stub\
        return controller.getLeftX();
    }

    @Override
    public double LeftStickY() {
        // TODO Auto-generated method stub
        return controller.getLeftY();
    }

    @Override
    public double RightStickX() {
        // TODO Auto-generated method stub
        return controller.getRightX();
    }

    @Override
    public double RightStickY() {
        // TODO Auto-generated method stub
        return controller.getRightY();
    }

    @Override
    public boolean RightBumper() {
        // TODO Auto-generated method stub
        return controller.getRightBumperButton();
    }

    @Override
    public boolean LeftBumper() {
        // TODO Auto-generated method stub
        return controller.getLeftBumperButton();
    }

    @Override
    public double RightTrigger() {
        // TODO Auto-generated method stub
        return controller.getRightTrigger();
    }

    @Override
    public double LeftTrigger() {
        // TODO Auto-generated method stub
        return controller.getLeftTrigger();
    }

    @Override
    public boolean RightStickButton() {
        // TODO Auto-generated method stub
        return controller.getRightStickButton();
    }

    @Override
    public boolean LeftStickButton() {
        // TODO Auto-generated method stub
        return controller.getLeftStickButton();
    }
    
}
