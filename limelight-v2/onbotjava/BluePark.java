package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * MAVİ Park (loading zone'a girer): PC Kontrol'deki "Otonom 6" planını çalıştırır (başlangıç konumu planın içinde).
 * Başlangıç: sağ kenarı 3 numaralı çizgide, arkası duvarda.
 */
@Autonomous(name = "Blue Park", group = "Mac", preselectTeleOp = "Blue TeleOp Orta")
public class BluePark extends OtonomTemel {
    public BluePark() {
        super("BLUE", true, 6);
    }
}