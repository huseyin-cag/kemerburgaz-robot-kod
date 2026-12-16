package org.firstinspires.ftc.teamcode;

public class BioSim {
    static long ms=1000;
    static int n;
    static void check(boolean c,String why){if(!c)throw new AssertionError(why);n++;}
    static double[][] view(double x,double y,double h,double pitch,int bits,boolean high){
        double[][] a=new double[16][];
        // Independent fixture: centers in mm, field order per Figure 9-17.
        double[] offset={-165.1,-69.85,69.85,165.1};
        double t=Math.toRadians(h),p=Math.toRadians(pitch);
        for(int i=0;i<16;i++)if((bits&(1<<i))!=0){
            boolean top=i<4||i>=12;
            double dx=(i<8?-323.85:323.85)+(top?-1:1)*offset[i%4]-x;
            double dy=(top?1:-1)*(high?331.3:296.6)-y;
            double f=dx*Math.cos(t)+dy*Math.sin(t)-150;
            double r=dx*Math.sin(t)-dy*Math.cos(t);
            double z=high?1117.7:755.3;
            a[i]=new double[]{r,f*Math.sin(p)-z*Math.cos(p),f*Math.cos(p)+z*Math.sin(p)};
        }
        return a;
    }
    static void feed(BioPoz b,double[][] v,double x,double y,double h){
        b.kes("stop");
        for(int i=0;i<24;i++){ms+=40;b.ekle(ms,ms,50,v,x,y,h);
            if(i==11)check(!b.yaz,"no single-window write");
        }
    }
    public static void main(String[] args){
        for(boolean u:new boolean[]{false,true})for(int side:new int[]{-1,1})
        for(int p:new int[]{15,30,40,55})for(int da:new int[]{-6,0,5}){
            int both=side<0?0xff0:0xf00f,one=side<0?0xf0:0xf;
            double h=side<0?90+da:-90+da, y=side*1500;
            BioPoz b=new BioPoz();
            feed(b,view(0,y,h,p,both,u),0,y,h);
            check(!b.kalibre()&&!b.yaz,"first");
            feed(b,view(0,y,h,p,both,u),0,y,h);
            check(!b.kalibre(),"same");
            feed(b,view(0,y-side*250,h,p,both,u),0,y-side*250,h);
            check(b.kalibre(),"pitch "+b.durum);
            double[][] v=view(0,y,h,p,both,u);
            feed(b,v,0,y,h);check(!b.yaz,"dead band");
            feed(b,v,110,y-side*900,h-4);
            check(b.yaz && Math.abs(b.x)<0.001 && Math.abs(b.y-y)<0.001 && Math.abs(b.h-h)<0.001,"dual "+b.durum);
            feed(b,v,0,y-side*1300,h);check(!b.yaz,"too large");
            feed(b,v,0,y,h+9);check(!b.yaz,"yaw outlier");
            feed(b,view(0,y,h,p,one,u),80,y,h);
            check(b.yaz && Math.abs(b.x)<0.001 && Math.abs(b.h-h)<0.001,"single");
            feed(b,view(0,y,h,p,one,u),300,y,h);check(!b.yaz,"one big");
            feed(b,view(0,y,h,p,one & 0x33,u),80,y,h);check(!b.yaz,"partial");
            for(double[] a:v)if(a!=null)a[1]+=120;
            feed(b,v,80,y,h);check(!b.yaz,"moving hive");
            v=view(0,y,h,p,both,u);
            for(int i=0;i<30;i++){ms+=40;b.ekle(ms,500,20,v,100,y,h);}
            check(!b.yaz,"same stamp");
            for(int i=0;i<30;i++){ms+=40;b.ekle(ms,ms,190,v,100,y,h);}
            check(!b.yaz,"stale");
            b.unut();check(!b.kalibre(),"reset");
        }
        System.out.println(n+" checks OK");
    }
}
