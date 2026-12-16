package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * MAVİ otonom 2: PC Kontrol'deki "Otonom 2" planını çalıştırır (başlangıç konumu planın içinde).
 * Plan bilgisayardaki otonom-planlayici.html ile çizilir.
 */
@Autonomous(name = "Blue Otonom 2", group = "Mac", preselectTeleOp = "Blue TeleOp")
public class BlueOtonom2 extends OtonomTemel {
    public BlueOtonom2() {
        super("BLUE", true, 2);
    }
}