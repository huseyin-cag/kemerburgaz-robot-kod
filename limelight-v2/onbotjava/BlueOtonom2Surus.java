package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * MAVİ otonom 2, SADECE SÜRÜŞ: "Otonom 2" planındaki noktalara gider; shooter, feeder,
 * intake ve flower mek çalışmaz (A / S / I / F adımları atlanır). Yolu denemek için.
 */
@Autonomous(name = "Blue Otonom 2 Surus", group = "Test")
public class BlueOtonom2Surus extends OtonomTemel {
    public BlueOtonom2Surus() {
        super("BLUE", true, 2, true);
    }
}