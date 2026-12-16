package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * MAVİ otonom 1, SADECE SÜRÜŞ: "Otonom 1" planındaki noktalara gider; shooter, feeder,
 * intake ve flower mek çalışmaz (A / S / I / F adımları atlanır). Yolu denemek için.
 */
@Autonomous(name = "Blue Otonom 1 Surus", group = "Test")
public class BlueOtonom1Surus extends OtonomTemel {
    public BlueOtonom1Surus() {
        super("BLUE", true, 1, true);
    }
}