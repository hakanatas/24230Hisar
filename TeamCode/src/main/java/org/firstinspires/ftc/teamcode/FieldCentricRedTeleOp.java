package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

/** Kırmızı ittifak: Vision.RED_TAG_GROUPS grubunun ortasına kilitlenir. Her şey FieldCentricTeleOp'ta. */
@Disabled // 11 Ara: maçta redTeleop / blueTeleop kullanılıyor. Geri açmak için bu satırı sil.
@TeleOp(name = "FieldCentric RED TeleOp", group = "TeleOp")
public class FieldCentricRedTeleOp extends FieldCentricTeleOp {
    @Override
    protected String tagGroups() {
        return Vision.RED_TAG_GROUPS;
    }
}
