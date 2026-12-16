package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * KIRMIZI otonom 1, SADECE SÜRÜŞ: "Otonom 1" planındaki noktalara gider; shooter, feeder,
 * intake ve flower mek çalışmaz (A / S / I / F adımları atlanır). Yolu denemek için.
 */
@Autonomous(name = "Red Otonom 1 Surus", group = "Test")
public class RedOtonom1Surus extends OtonomTemel {
    public RedOtonom1Surus() {
        super("RED", false, 1, true);
    }
}