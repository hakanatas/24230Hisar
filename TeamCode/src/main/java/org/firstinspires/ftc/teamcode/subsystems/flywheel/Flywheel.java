package org.firstinspires.ftc.teamcode.subsystems.flywheel;

import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.lib.Util;
import org.firstinspires.ftc.teamcode.wrappers.WEncoder;
import org.firstinspires.ftc.teamcode.wrappers.WSubsystem;
import org.firstinspires.ftc.teamcode.wrappers.WVelocityGroup;


@Configurable
public class Flywheel extends WSubsystem {
    /**
     * Toparlanma takviyesi (bang-bang): hız hedefin BOOST_BELOW_RPM kadar altına düşünce motora TAM GÜÇ verilir,
     * hedefe yaklaşınca normal PID + ileri besleme devam eder. Panels'ten aç/kapa: Configurables > Flywheel.
     */
    public static boolean BOOST_ENABLED = true;
    public static double BOOST_BELOW_RPM = 50.0;
    /** Hız hedefin bu kadar (RPM) içindeyse "hızda" sayılır: kapı açılır / besleme devam eder. */
    public static double HIZ_TOLERANS_RPM = 75.0;

//    public static double ks=0.0;
//    public static double kv=0.0;
//    public static double kp=0.0;
    public static boolean TUNING = false;
    DcMotorEx masterShooterMotor;
    DcMotorEx slaveShooterMotor;
    WVelocityGroup VelocityController;
    WEncoder encoder;

    @Override
    public void init(HardwareMap hardwareMap) {
        masterShooterMotor = hardwareMap.get(DcMotorEx.class,"masterShooterMotor"); //s1
        slaveShooterMotor = hardwareMap.get(DcMotorEx.class,"slaveShooterMotor"); //s2

        masterShooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        slaveShooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        masterShooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        slaveShooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        encoder = new WEncoder(new MotorEx(hardwareMap, "masterShooterMotor").encoder);

        VoltageSensor vs = hardwareMap.voltageSensor.iterator().next();
        VelocityController = new WVelocityGroup(encoder,masterShooterMotor,slaveShooterMotor)
                .setVoltageSupplier(vs::getVoltage)
                .setVoltage(0)
                .setVoltageReadInterval(0.05) // atış sırasındaki voltaj düşüşünü hızlı takip et (önce 0.25 s)
                .setPIDController(new PIDController(0.03,0.0,0.0))
                .setFeedforwardSimple(0.0004,0.00476,0.0); // kV 0.006 idi: flywheel hedefin ~57 RPM üstüne oturuyordu (10 Ara ölçüm: 1600 -> 1657)
    }

    public boolean IsAtSetpoint(){
        return Util.epsilonEquals(getShooterRPM(),VelocityController.getTargetVelocity(),HIZ_TOLERANS_RPM);
    }
    public void setSetpointRPM(double rpm){
        VelocityController.setTargetVelocity(rpm);
    }

    public double getShooterRPM(){
        return VelocityController.getVelocity();
    }

    public double getTarget() { return VelocityController.getTargetVelocity(); }

    /** Motora verilen güç (-1..1). 1.0'a dayanıyorsa motor elinden geleni yapıyor demektir. */
    public double getPower() { return VelocityController.getPower(); }

    public double getBatteryVoltage() { return VelocityController.getBatteryVoltage(); }

    public boolean isBoosting() { return VelocityController.isBoosting(); }

    @Override
    public void periodic() {
        VelocityController.setBoostBelow(BOOST_ENABLED ? BOOST_BELOW_RPM : 0.0);
//        if (TUNING) {
//            VelocityController.setFeedforwardSimple(ks, kv, 0.0);
//            VelocityController.setPID(kp, 0.0, 0.0);
//        }
        VelocityController.periodic();
    }

    @Override
    public void read() {
        VelocityController.read();
    }


    @Override
    public void write() {
        VelocityController.write();
    }

    @Override
    public void reset() {
        setSetpointRPM(0.0);
    }
}
