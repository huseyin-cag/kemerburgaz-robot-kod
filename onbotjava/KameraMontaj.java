package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/** Kamera eksenleri sağ, aşağı, ileri. Robot eksenleri ileri, sol, yukarı.
 * Aynı sabit hedefin dünya koordinatları bütün duraklarda eşit olmalı.
 * Bilinmeyen saha başlangıcı, dünya ortalaması çıkarılınca yok olur.
 */
final class KameraMontaj {
    final ArrayList<double[]> durak = new ArrayList<>();
    // ileri, sol, yukarı (mm), yaw sola, pitch yukarı, roll ileri ekseninde (radyan)
    final double[] ayar = {0, 0, 150, 0, Math.toRadians(30), 0};
    double rms, enKotu;
    String durum = "Ayni hucreye bak";
    boolean uygun;

    static double[] ortalama(Position[] v, int ilk) {
        double[] a=new double[6];
        int n=0;
        for(int i=0;i<2;i++) {
            Position p=v[ilk+i], q=v[ilk+3-i];
            if(p==null || q==null) continue;
            a[3]+=p.x+q.x;
            a[4]+=p.y+q.y;
            a[5]+=p.z+q.z;
            n+=2;
        }
        if(n==0) return null;
        for(int i=3;i<6;i++) a[i]/=n;
        return a;
    }

    static double[] robot(double[] a, double x, double y, double z) {
        double cr = Math.cos(a[5]), sr = Math.sin(a[5]);
        double cp = Math.cos(a[4]), sp = Math.sin(a[4]);
        double cy = Math.cos(a[3]), sy = Math.sin(a[3]);
        double sol = -x * cr + y * sr;
        double yukari = -x * sr - y * cr;
        double ileri = z * cp - yukari * sp;
        return new double[]{a[0] + ileri * cy - sol * sy, a[1] + ileri * sy + sol * cy,
                a[2] + z * sp + yukari * cp};
    }

    private double[] hata(double[] a) {
        double[] r = new double[3 * durak.size()];
        double sx = 0, sy = 0;
        int i = 0;
        for (double[] d : durak) {
            double[] v = robot(a, d[3], d[4], d[5]);
            double c = Math.cos(d[2]), s = Math.sin(d[2]);
            sx += r[i++] = d[0] + c * v[0] - s * v[1];
            sy += r[i++] = d[1] + s * v[0] + c * v[1];
            r[i++] = v[2]; // Yükseklik, çözümden sonra etiket referansına bağlanır.
        }
        double sz = 0;
        for (i = 2; i < r.length; i += 3) sz += r[i];
        for (i = 0; i < r.length; i += 3) {
            r[i] -= sx / durak.size();
            r[i+1] -= sy / durak.size();
            r[i+2] -= sz / durak.size();
        }
        return r;
    }

    // Ölçekli Gauss-Newton. Açı adımı 0.001 radyan, öteleme adımı 1 mm.
    private static final int[] INDEX = {0,1,3,4,5};
    private static final double[] SCALE = {1,1,.001,.001,.001};
    private boolean adim() {
        double[] r = hata(ayar);
        double[][] j = new double[5][];
        for (int k=0; k<5; k++) {
            double[] a = ayar.clone();
            a[INDEX[k]] += SCALE[k] * .01;
            j[k] = hata(a);
            for (int i=0; i<r.length; i++) j[k][i] = (j[k][i]-r[i]) / .01;
        }
        double[][] m = new double[5][6];
        for (int k=0; k<5; k++) for (int i=0; i<r.length; i++) {
            for (int b=0; b<5; b++) m[k][b] += j[k][i] * j[b][i];
            m[k][5] -= j[k][i] * r[i];
        }
        for (int k=0; k<5; k++) {
            double pivot = m[k][k];
            if (!(pivot > .005 * durak.size())) return false;
            for (int b=k; b<=5; b++) m[k][b] /= pivot;
            for (int i=0; i<5; i++) if (i!=k) {
                double f = m[i][k];
                for (int b=k; b<=5; b++) m[i][b] -= f * m[k][b];
            }
        }
        for (int k=0; k<5; k++) ayar[INDEX[k]] += SCALE[k] * Math.max(-200,Math.min(200,m[k][5]));
        return true;
    }

    void hesapla(double seviye) {
        uygun = false;
        double aci=0, uzak=0, yan=0;
        for (double[] a:durak) for (double[] b:durak) {
            aci = Math.max(aci, Math.abs(Math.IEEEremainder(a[2]-b[2],2*Math.PI)));
            uzak = Math.max(uzak,Math.abs(a[5]-b[5]));
            yan = Math.max(yan,Math.abs(a[3]-b[3]));
        }
        durum = String.format(Locale.US,"%d/8 | yon %.0f/40 derece | derinlik %.0f/450 | yatay %.0f/300 mm",
                durak.size(), Math.toDegrees(aci), uzak, yan);
        if (durak.size()<8 || aci<Math.toRadians(40) || uzak<450 || yan<300) return;
        double[] ilk = {0,0,0,0,Math.toRadians(30),0};
        System.arraycopy(ilk,0,ayar,0,6);
        for (int it=0; it<12; it++) if (!adim()) {
            durum = "Farkli acilardan ve mesafelerden olc";
            return;
        }
        double z=0;
        for (double[] d:durak) z += robot(ayar,d[3],d[4],d[5])[2];
        ayar[2] = seviye - z / durak.size();
        double[] r = hata(ayar);
        double toplam=0;
        enKotu=0;
        for (int i=0; i<r.length; i+=3) {
            double kare = r[i]*r[i]+r[i+1]*r[i+1]+r[i+2]*r[i+2];
            toplam += kare;
            enKotu = Math.max(enKotu, Math.sqrt(kare));
        }
        rms=Math.sqrt(toplam/durak.size());
        uygun = rms<30 && enKotu<60 && Math.abs(ayar[0])<300 && Math.abs(ayar[1])<300
                && ayar[2]>0 && ayar[2]<550 && Math.abs(ayar[3])<.6 && Math.abs(ayar[5])<.5
                && ayar[4]>-.1 && ayar[4]<1.5;
        durum = String.format(Locale.US,"RMS %.1f / maks %.1f mm | %s\nIleri %.1f Sol %.1f Z %.1f mm\nYaw %.2f Pitch %.2f Roll %.2f",
                rms,enKotu,uygun?"Y: kaydet":"Referans ve duraklari kontrol et",ayar[0],ayar[1],ayar[2],
                Math.toDegrees(ayar[3]),Math.toDegrees(ayar[4]),Math.toDegrees(ayar[5]));
    }
}
