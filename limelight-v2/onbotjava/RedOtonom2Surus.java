package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * KIRMIZI otonom 2, SADECE SÜRÜŞ: "Otonom 2" planındaki noktalara gider; shooter, feeder,
 * intake ve flower mek çalışmaz (A / S / I / F adımları atlanır). Yolu denemek için.
 */
@Autonomous(name = "Red Otonom 2 Surus", group = "Test")
public class RedOtonom2Surus extends OtonomTemel {
    public RedOtonom2Surus() {
        super("RED", false, 2, true);
    }
}