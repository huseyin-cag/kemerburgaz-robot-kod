package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * MAVİ otonom 1: PC Kontrol'deki "Otonom 1" planını çalıştırır (başlangıç konumu planın içinde).
 * Plan bilgisayardaki otonom-planlayici.html ile çizilir.
 */
@Autonomous(name = "Blue Otonom 1", group = "Mac", preselectTeleOp = "Blue TeleOp")
public class BlueOtonom1 extends OtonomTemel {
    public BlueOtonom1() {
        super("BLUE", true, 1);
    }
}