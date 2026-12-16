package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * MAVİ otonom 4: PC Kontrol'deki "Otonom 4" planını çalıştırır (başlangıç konumu planın içinde).
 * Plan bilgisayardaki otonom-planlayici.html ile çizilir.
 */
@Autonomous(name = "Blue Otonom 4", group = "Mac", preselectTeleOp = "Blue TeleOp")
public class BlueOtonom4 extends OtonomTemel {
    public BlueOtonom4() {
        super("BLUE", true, 4);
    }
}