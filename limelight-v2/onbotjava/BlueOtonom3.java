package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * MAVİ otonom 3: PC Kontrol'deki "Otonom 3" planını çalıştırır (başlangıç konumu planın içinde).
 * Plan bilgisayardaki otonom-planlayici.html ile çizilir.
 */
@Autonomous(name = "Blue Otonom 3", group = "Mac", preselectTeleOp = "Blue TeleOp")
public class BlueOtonom3 extends OtonomTemel {
    public BlueOtonom3() {
        super("BLUE", true, 3);
    }
}