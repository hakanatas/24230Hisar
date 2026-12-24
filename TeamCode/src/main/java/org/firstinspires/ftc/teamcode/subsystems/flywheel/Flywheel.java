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
     * false: iki motor birden çalışır. true: sadece masterShooterMotor çalışır, slave'e hiç güç verilmez
     * (Robot Configuration'da olmasa da olur). TÜM OpMode'lar için geçerli. KS / KV buna göre kendiliğinden seçilir.
     */
    public static final boolean TEK_MOTOR = true;
    /**
     * Flywheel'in dönüş yönü. true: master ters, slave ileri. false: master ileri, slave ters.
     * İki motor her zaman birbirinin tersi yöndedir. 22 Ara: false ters döndürüyordu -> true.
     * 23 Ara: kayış değişiminden sonra tek motorla true ters döndürdü -> false.
     */
    public static final boolean MASTER_TERS = false;

    /**
     * Kayış/dişli oranı: motordaki diş / flywheel'deki diş. Encoder motorda, flywheel RPM bununla hesaplanır.
     * Oran değişince BURAYI değiştir, sonra test/FlywheelPIDFAyar'da X'i yeniden yap (KS/KV/KP orana bağlı).
     * 24 Ara: 2/3 -> 1/1. Hız artık 42.9 RPM'lik basamaklarla okunuyor (2/3'te 28.6 idi).
     */
    public static final double ORAN = 1.0;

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
    public static double KS = TEK_MOTOR ? 1.2398 : 1.1554; // 24 Ara: tek motor, oran 1/1, otomatik ayar 2950 RPM (oran 2/3: 2950 RPM: 1.5698; 2900 RPM: 1.6527; 23 Ara 2500 RPM: 1.3415; eski kayışla: 2.0788; eski flywheel: 2.19)
    /** Her 1 RPM için volt (hedef hızı tutmak için gereken ana güç). */
    public static double KV = TEK_MOTOR ? 0.002197 : 0.001991; // 24 Ara: aynı ayar, R²=0.999 (iki motor: 2/3 orandaki 0.002987 x 2/3) (oran 2/3: 2950 RPM: 0.003023; 2900 RPM: 0.003071; 23 Ara 2500 RPM: 0.003059; eski flywheel: 0.003346)
    /** İvme için volt (kullanılmıyor). */
    public static double KA = 0.0;
    /** Hız hatası (RPM) başına volt: düşünce ne kadar sert toparlasın. */
    public static double KP = TEK_MOTOR ? 0.0323 : 0.02; // 24 Ara: aynı ayar, 200 RPM düşüşü 0.21 sn'de topluyor, aşma 11 RPM (iki motor: 0.03 x 2/3) (oran 2/3: 2950 RPM: 0.0226; 2900 RPM: 0.0206; 23 Ara 2500 RPM: 0.0368). İki motor: ayarlanmadı, eski değer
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
        slaveShooterMotor = TEK_MOTOR
                ? hardwareMap.tryGet(DcMotorEx.class,"slaveShooterMotor") // yoksa null, hata vermez
                : hardwareMap.get(DcMotorEx.class,"slaveShooterMotor"); //s2

        // Encoder'ın işareti motor yönüyle birlikte döner: ileri güç her zaman artı RPM okur.
        DcMotorSimple.Direction masterYon = MASTER_TERS
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
        masterShooterMotor.setDirection(masterYon);
        masterShooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        if (slaveShooterMotor != null) {
            slaveShooterMotor.setDirection(masterYon.inverted());
            slaveShooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // hâlâ takılıysa fren yapmasın
        }

        encoder = new WEncoder(new MotorEx(hardwareMap, "masterShooterMotor").encoder);

        VoltageSensor vs = hardwareMap.voltageSensor.iterator().next();
        VelocityController = (TEK_MOTOR
                ? new WVelocityGroup(encoder,masterShooterMotor)
                : new WVelocityGroup(encoder,masterShooterMotor,slaveShooterMotor))
                .setVelocityScaling(60.0 / 28.0 * ORAN) // tick/sn -> flywheel RPM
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
