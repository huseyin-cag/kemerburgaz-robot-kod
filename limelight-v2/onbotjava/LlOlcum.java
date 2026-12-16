package org.firstinspires.ftc.teamcode;

/** Yalnizca matematik. mm, derece. Her blok tek CELL, dort ardışık ID. */
public final class LlOlcum {
    public static final int KARE = 10;
    public double x, y;
    public int sayi;
    private int grup = -1;
    private double ilkX, ilkY, sonT = -1;
    private long sonMs = -1, basMs;
    public String neden = "Bekle";

    public void kes(String s) { sayi = 0; neden = s; }

    // Limelight robot space: ileri, sag, yukari. Saha.java: ileri, sol.
    public static double[] saha(double[] p, double h) {
        double a = Math.toRadians(h), c = Math.cos(a), s = Math.sin(a);
        return new double[]{p[0]*c + p[1]*s, p[0]*s - p[1]*c, p[2]};
    }

    public static boolean uygun(double[] p) {
        return p != null && Math.hypot(p[0],p[1]) < 3500 &&
            p[2] > 350 && p[2] < 2100;
    }

    public boolean yeni(double t, long ms, double yas) {
        if (!(t > 0 && t < Double.MAX_VALUE && yas >= 0 && yas < 140)) {
            kes("Eski/gecersiz kare"); return false;
        }
        if (ms - sonMs > 180) kes("Kare araligi");
        if (t == sonT) return false;
        if (t < sonT) kes("Kamera yeniden basladi");
        sonT = t; sonMs = ms; return true;
    }

    // Bir hucredeki etiketlerin AYRI AYRI buldugu merkezler uyusmali.
    public boolean hesapla(double[][] harita, double[][] an, double h, long ms) {
        int en = 0, sec = -1;
        double bx = 0, by = 0;
        for (int g=0; g<16; g+=4) {
            int n = 0;
            double sx = 0, sy = 0, x0 = 0, y0 = 0;
            boolean iyi = true;
            for (int i=g; i<g+4; i++) {
                if (an[i] == null || harita[i] == null) continue;
                double[] v = saha(an[i],h), ref = harita[i];
                double px = ref[0]-v[0], py = ref[1]-v[1];
                if (!uygun(an[i]) || !(Math.abs(ref[2]-v[2]) < 45 &&
                        Math.abs(px)<1829 && Math.abs(py)<1829)) iyi=false;
                if (n==0) { x0=px; y0=py; }
                if (Math.hypot(px-x0,py-y0)>45) iyi=false;
                sx+=px; sy+=py; n++;
            }
            if (!iyi || n<3) continue;
            if (en>0 && Math.hypot(sx/n-bx,sy/n-by)>55) {
                kes("Hucreler uyusmuyor"); return false;
            }
            if (n>en) { en=n; sec=g; bx=sx/n; by=sy/n; }
        }
        if (en<3) { kes("3 kayitli ID / yukseklik kontrolu"); return false; }
        if (grup!=sec || Math.hypot(bx-ilkX,by-ilkY)>25) sayi=0;
        if (sayi==0) { ilkX=bx; ilkY=by; basMs=ms; grup=sec; x=0; y=0; }
        sayi++; x+=(bx-x)/sayi; y+=(by-y)/sayi;
        neden="ID "+(30+sec)+"-"+(33+sec)+"  kare "+sayi;
        return sayi>=KARE && ms-basMs>=260;
    }

    public static boolean yazilabilir(double fark) { return fark>=35 && fark<=250; }
}
