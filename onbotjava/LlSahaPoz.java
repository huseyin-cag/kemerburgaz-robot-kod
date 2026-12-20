package org.firstinspires.ftc.teamcode;

import java.util.Arrays;

/** Takımın BioPoz saha modeli. 30–33 yüzünde hem Y hem etiket sırası ters. */
final class LlSahaPoz {
    static final double X=-323.85, Y=-331.3, Z=1267.7;
    static final double[] DX={-165.1,-69.85,69.85,165.1};
    // x, y, açı (radyan), kamera merkez vektörü, etiketlerin dört kamera vektörü
    static final int BOY=18;

    static double[] medyan(double[][] ornek, int n) {
        double[] sonuc=new double[BOY], kolon=new double[n];
        for(int i=0;i<BOY;i++) {
            for(int j=0;j<n;j++) kolon[j]=ornek[j][i];
            Arrays.sort(kolon);
            sonuc[i]=kolon[n/2];
        }
        return sonuc;
    }

    // Robot çerçevesindeki etiket sırasının eğimi saha açısını verir.
    static double[] poz(double[] a,double[] d,int yon) {
        double ileri=0, sol=0, u=0, v=0, den=0;
        double[][] p=new double[4][];
        for(int i=0;i<4;i++){
            int j=6+3*i;
            p[i]=KameraMontaj.robot(a,d[j],d[j+1],d[j+2]);
            if(!(Math.abs(p[i][2]-Z)<65)) return null;
            ileri+=p[i][0]/4;
            sol+=p[i][1]/4;
            u+=p[i][0]*DX[i];
            v-=p[i][1]*DX[i];
            den+=DX[i]*DX[i];
        }
        if(!(Math.abs(Math.hypot(u,v)/den-1)<.10)) return null;
        double h=Math.atan2(yon*v,yon*u), c=Math.cos(h), s=Math.sin(h);
        for(int i=0;i<4;i++) {
            if(Math.hypot(p[i][0]-ileri-yon*DX[i]*c,p[i][1]-sol+yon*DX[i]*s)>35) return null;
        }
        return new double[]{X-c*ileri+s*sol,yon*Y-s*ileri-c*sol,h};
    }

    static double fark(double a,double b) {
        return Math.IEEEremainder(a-b,2*Math.PI);
    }
}
