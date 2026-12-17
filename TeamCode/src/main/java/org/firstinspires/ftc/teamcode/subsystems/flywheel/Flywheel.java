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
    public static boolean BOOST_ENABLED = false; // 16 Ara: deneme 1 - takviye kapalı (toparlanma sonrası +60 sıçrama takviyeden mi?)
    public static double BOOST_BELOW_RPM = 25.0; // 15 Ara: 50 -> 25 -> 15 -> 25 (16 Ara: 60 denendi, bozdu)
    /** 16 Ara: takviye gücü. 1.0 = tam güç (toplar arası ~+50 RPM hedef aşımı yapıyordu). Normal güç ~0.67 (1820 RPM). */
    public static double BOOST_POWER = 0.85;
    /** Hız hedefin bu kadar (RPM) içindeyse "hızda" sayılır: kapı açılır / besleme devam eder. */
    public static double HIZ_TOLERANS_RPM = 75.0; // 16 Ara: 40 denendi, sabaha geri alındı

    // PIDF katsayıları (volt cinsinden; batarya voltajına bölünerek güce çevrilir).
    // Her döngüde uygulanır: Panels > Configurables > Flywheel'den canlı değiştirilebilir.
    // Ayar için: test/FlywheelPIDFAyar OpMode'u. İyi değeri bulunca BURAYA yaz.
    /** Sürtünmeyi yenmek için sabit volt. */
    public static double KS = 2.19; // 15 Ara: flywheel ağırlığı değişti, PIDF testi ölçümü (eski 0.0004)
    /** Her 1 RPM için volt (hedef hızı tutmak için gereken ana güç). */
    public static double KV = 0.003346; // 15 Ara: PIDF testi ölçümü, R²=0.998 (eski 0.00476 -> 1780'de ~0.3 V fazla veriyordu)
    /** İvme için volt (kullanılmıyor). */
    public static double KA = 0.0;
    /** Hız hatası (RPM) başına volt: düşünce ne kadar sert toparlasın. */
    public static double KP = 0.03; // 15 Ara basamak testi: yerleşme 0.11 sn, oturma hatası +4 RPM -> değiştirilmedi
    public static double KI = 0.0;
    public static double KD = 0.0;

    /** NaN değilse açık döngü: motora bu kadar volt verilir (PID/FF/takviye kapalı). Sadece ayar testi için. */
    private double acikDonguVolt = Double.NaN;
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
                .setPIDController(new PIDController(KP, KI, KD))
                .setFeedforwardSimple(KS, KV, KA);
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
        if (!Double.isNaN(acikDonguVolt)) {
            // Açık döngü (ayar testi): sabit volt, geri besleme yok
            VelocityController.setBoostBelow(0.0);
            VelocityController.setPID(0.0, 0.0, 0.0);
            VelocityController.setFeedforwardConstant(acikDonguVolt);
            VelocityController.setTargetVelocity(acikDonguVolt > 0 ? 1.0 : 0.0);
        } else {
            VelocityController.setBoostBelow(BOOST_ENABLED ? BOOST_BELOW_RPM : 0.0);
            VelocityController.setBoostPower(BOOST_POWER);
            VelocityController.setFeedforwardSimple(KS, KV, KA);
            VelocityController.setPID(KP, KI, KD);
        }
        VelocityController.periodic();
    }

    /** Ayar testi: motora sabit volt ver (PID/FF/takviye devre dışı). */
    public void setOpenLoopVolts(double volts) { acikDonguVolt = volts; }

    /** Ayar testi bitti: normal hız kontrolüne dön (hedef 0'a çekilir). */
    public void clearOpenLoop() {
        if (!Double.isNaN(acikDonguVolt)) {
            acikDonguVolt = Double.NaN;
            VelocityController.setTargetVelocity(0.0);
        }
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
        acikDonguVolt = Double.NaN;
        setSetpointRPM(0.0);
    }
}
