package org.firstinspires.ftc.teamcode;

/** BIOBUZZ, mm ve derece. Kamera uzayi sag, asagi, ileri.
 * Mekanik varsayim: merkezde, one bakiyor, roll/yaw sifir. Pitch otomatik.
 * FIRST ARENA sekil 9-9/10/15/17. Y ve Z yaklasik, dogrudan CAD olcumu degil.
 */
public final class BioPoz {
    static final double ILERI=150, YUKARI=150;
    static final double[] DX={-165.1,-69.85,69.85,165.1};
    static final int N=12;
    private final double[][] ort=new double[16][3];
    private int maske,k;
    private int onMaske;
    private long onMs;
    private double onX,onY,onH;
    private long ilk,son;
    private double damga=Double.NaN;
    private double aday=Double.NaN, egim=Double.NaN,ilkX,ilkY,ilkH;
    public String durum="Olcum bekle";
    public double x,y,h;
    public boolean yaz;
    public int grup;
    public void kes(String s){k=0; onMaske=0; yaz=false; durum=s;}
    public void unut(){kes("Referans yenilendi"); aday=egim=Double.NaN;}
    public boolean kalibre(){return !Double.isNaN(egim);}
    static double fark(double a){return Math.IEEEremainder(a,360);}
    static double sin(double a){return Math.sin(Math.toRadians(a));}
    static double cos(double a){return Math.cos(Math.toRadians(a));}
    static double atan(double y,double x){return Math.toDegrees(Math.atan2(y,x));}
    static double isaret(int g){return g==0||g==12?1:-1;}
    static double merkez(int g){return g<8?-323.85:323.85;}
    static double yatay(int g,int i){return -isaret(g)*DX[i-g];}
    // Milin yuksekligi 1116.5. Agiz alt kenari 1359. Tag sirasi agizdan 7.188 inc geride.
    static double derinlik(boolean ust){return ust?331.3:296.6;}
    static double seviye(boolean ust){return ust?1267.7:905.3;}

    // Her karede 3+ etiket, sabit ID kumesi. Ayni kameradan tekrar okuma sayilmaz.
    public void ekle(long ms,double ts,double yas,double[][] a,double px,double py,double ph) {
        yaz=false;
        if(!(yas>=0 && yas<140 && ts>0 && ts<Double.MAX_VALUE &&
            Math.abs(px)<2400 && Math.abs(py)<2400 && Math.abs(ph)<10000)){
            kes("Eski/gecersiz veri");return;
        }
        if(ms-son>180 || ts<damga) kes("Kare araligi");
        if(ts==damga)return;
        son=ms;damga=ts;
        int mask=0;
        for(int g=0;g<16;g+=4){
            int b=0;
            for(int i=g;i<g+4;i++) if(a[i]!=null && a[i][2]>100 && a[i][2]<3600 &&
                Math.abs(a[i][0])<3000 && Math.abs(a[i][1])<3000)b|=1<<i;
            if(Integer.bitCount(b)>=3) mask|=b;
        }
        if(mask==0){kes("Ayni CELL'den 3 ID bekle");return;}
        if(mask!=maske)kes("ID degisti");
        maske=mask;
        for(int i=0;i<16;i++) if((mask&(1<<i))!=0)for(int j=0;j<3;j++){
            if(k>0 && Math.abs(a[i][j]-ort[i][j])>42){kes("Etiket hareketli");return;}
            ort[i][j]=(k*ort[i][j]+a[i][j])/(k+1);
        }
        if(k++==0)ilk=ms;
        if(k<N || ms-ilk<300){durum="Kare "+k;return;}
        k=0;
        int eski=onMaske;
        onMaske=0;
        if(!kalibre()){
            double p=Double.NaN;
            for(int g=0;g<16;g+=4)if((mask&(15<<g))!=0){
                double q=egimBul(g,px,py,ph);
                if(Double.isNaN(q))continue;
                if(!Double.isNaN(p)&&Math.abs(q-p)>2){durum="Egim celiskisi";return;}
                p=q;
            }
            if(Double.isNaN(p)){durum="Montaj/poz uyusmuyor";return;}
            if(Double.isNaN(aday)||Math.abs(aday-p)>1.5){
                aday=p;ilkX=px;ilkY=py;ilkH=ph;durum="Ilk otomatik referans";return;
            }
            if(Math.hypot(px-ilkX,py-ilkY)<180 && Math.abs(fark(ph-ilkH))<12){
                durum="Farkli gorus bekle";return;
            }
            egim=(aday+p)/2;durum=String.format("Egim %.1f derece",egim);return;
        }
        grup=0; x=y=h=0;
        for(int g=0;g<16;g+=4)if((mask&(15<<g))!=0){
            double[] t=coz(g,ph);
            if(t==null){durum="HIVE / geometri red";return;}
            if(grup>0 && (Math.hypot(t[0]-x/grup,t[1]-y/grup)>55 ||
                    Math.abs(t[2]-h/grup)>1.6)){durum="CELL celiskisi";return;}
            x+=t[0];y+=t[1];h+=t[2];grup++;
        }
        x/=grup;y/=grup;h/=grup;
        double d=Math.hypot(x-px,y-py);
        // Tek grup ile sadece kucuk kayma. Buyuk XY veya yon hatasi iki bagimsiz HIVE ister.
        boolean cift=(mask&255)!=0 && (mask&65280)!=0;
        if(!(Math.abs(x)<1660 && Math.abs(y)<1660 && d<=(cift?1200:250)
               && Math.abs(h)<=(cift?7:2.0))){durum="Fark buyuk / ek HIVE gerekli";return;}
        if(!cift){
            // Tek siradan yon tahmini gurultulu. XY icin de Pinpoint yonunu koru.
            double aci=Math.toRadians(-h), cx=0,cy=0;
            for(int g=0;g<16;g+=4)if((mask&(15<<g))!=0){cx+=merkez(g);cy+=isaret(g)*derinlik(ustMu(g));}
            cx/=grup;cy/=grup;
            double u=x-cx,v=y-cy;
            x=cx+u*Math.cos(aci)-v*Math.sin(aci);y=cy+u*Math.sin(aci)+v*Math.cos(aci);
            h=0;d=Math.hypot(x-px,y-py);
            if(!(d<=250 && Math.abs(x)<1660 && Math.abs(y)<1660)){durum="Tek HIVE red";return;}
        }
        boolean gerekli=d>=35 || Math.abs(h)>=1.5;
        durum=String.format("%d CELL fark %.0f mm / %+.1f derece",grup,d,h);
        h=fark(ph+h);
        if(!gerekli)return;
        if(eski==mask && ms-onMs<1400 && Math.hypot(x-onX,y-onY)<25 &&
                Math.abs(fark(h-onH))<0.9){
            yaz=true;
        }else{
            onMaske=mask;onX=x;onY=y;onH=h;onMs=ms;
            durum+=" teyit bekle";
        }
    }
    private double egimBul(int g,double px,double py,double ph){
        double sag=0,asagi=0,ileri=0,n=0;
        for(int i=g;i<g+4;i++)if((maske&(1<<i))!=0){
            double dx=merkez(g)+yatay(g,i)-px;
            sag+=ort[i][0]-dx*sin(ph);
            asagi+=ort[i][1];ileri+=ort[i][2];n++;
        }
        double sonuc=Double.NaN;
        for(int m=0;m<2;m++){
            boolean u=m==1;
            double dy=isaret(g)*derinlik(u)-py,fx=0;
            for(int i=g;i<g+4;i++)if((maske&(1<<i))!=0)
                fx+=(merkez(g)+yatay(g,i)-px)*cos(ph)/n;
            double f=fx+dy*sin(ph)-ILERI,z=seviye(u)-YUKARI;
            if(f<200 || Math.abs(sag/n+dy*cos(ph))>60 ||
                Math.abs(Math.hypot(f,z)-Math.hypot(ileri/n,asagi/n))>55)continue;
            double q=atan(z,f)+atan(asagi,ileri);
            if(q<0||q>85||!Double.isNaN(sonuc))return Double.NaN;
            sonuc=q;
        }
        return sonuc;
    }
    private double z(int i){return ort[i][2]*sin(egim)-ort[i][1]*cos(egim)+YUKARI;}
    private boolean ustMu(int g){
        for(int i=g;i<g+4;i++)if((maske&(1<<i))!=0)return z(i)>1100;
        return false;
    }
    private double ileri(int i){return ILERI+ort[i][2]*cos(egim)+ort[i][1]*sin(egim);}
    private double[] coz(int g,double ph){
        boolean u=ustMu(g);
        double f=0,r=0,t=0,n=0;
        for(int i=g;i<g+4;i++)if((maske&(1<<i))!=0){
            if(Math.abs(z(i)-seviye(u))>45)return null;
            f+=ileri(i);r+=ort[i][0];t+=yatay(g,i);n++;
        }
        f/=n;r/=n;t/=n;
        double df=0,dr=0,den=0;
        for(int i=g;i<g+4;i++)if((maske&(1<<i))!=0){
            double a=yatay(g,i)-t;
            df+=a*(ileri(i)-f);dr+=a*(ort[i][0]-r);den+=a*a;
        }
        double a=atan(dr,df);
        if(Math.abs(Math.hypot(df,dr)/den-1)>0.07)return null;
        for(int i=g;i<g+4;i++)if((maske&(1<<i))!=0){
            double b=yatay(g,i)-t;
            if(Math.hypot(ileri(i)-f-b*cos(a),ort[i][0]-r-b*sin(a))>22)return null;
        }
        return new double[]{merkez(g)+t-f*cos(a)-r*sin(a),
            isaret(g)*derinlik(u)-f*sin(a)+r*cos(a),fark(a-ph)};
    }
}
