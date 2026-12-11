package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

/** Mavi ittifak: Vision.BLUE_TAG_GROUPS grubunun ortasına kilitlenir. Her şey FieldCentricTeleOp'ta. */
@Disabled // 11 Ara: maçta redTeleop / blueTeleop kullanılıyor. Geri açmak için bu satırı sil.
@TeleOp(name = "FieldCentric BLUE TeleOp", group = "TeleOp")
public class FieldCentricBlueTeleOp extends FieldCentricTeleOp {
    @Override
    protected String tagGroups() {
        return Vision.BLUE_TAG_GROUPS;
    }
}
