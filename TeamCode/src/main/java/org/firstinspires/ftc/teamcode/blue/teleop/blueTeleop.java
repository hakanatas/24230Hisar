package org.firstinspires.ftc.teamcode.blue.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.red.teleop.redTeleop;

/**
 * 17 Ara: Mavi TeleOp = redTeleop'un AYNISI. Tek fark kirmiziIttifak() = false:
 * Limelight pipeline 1 (mavi tag'ler) ve ışık mavi. Atış, besleme, RPM, tuşlar, otonomdan gelen konum hepsi ortak;
 * redTeleop'ta yapılan her değişiklik buraya da otomatik gelir.
 */
@TeleOp(name = "blueTeleop")
public class blueTeleop extends redTeleop {

    @Override
    protected boolean kirmiziIttifak() {
        return false;
    }
}
