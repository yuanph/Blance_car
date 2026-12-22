using System;
using System.Globalization;

namespace CarRemote
{
    // Angles in degrees, rates in deg/s. Immutable once passed to the UI.
    sealed class YawPoint
    {
        public const string Header="utc,segment,source,seq,board_ms,flags,motor_enabled,imu_valid,dt_s,L_input,R_input,Z_input,board_bias_dps,dL_deg,dR_deg,gyro_dps,wheel_dps,gyro_yaw_deg,wheel_yaw_deg,fused_yaw_deg,bias_dps,pred_deg,innovation_deg,gate_deg,K_yaw,K_bias,P_yaw,P_cross,P_bias,Q_yaw,Q_bias,R_deg2,NIS,state,missing,crc_bad";
        public double Gyro,Wheel,Yaw,Bias,Rate,WheelRate,Innovation,Gate,K,Kb,Dt,P,C,B,Q,R,Nis,Pred,DL,DR;
        public string State;
        public int Segment;
        public bool Raw;
        public double InitialBias;
        public string Csv(int seq,uint ms,int flags,double l,double r,double z,int loss,int bad)
        {
            object[] a={DateTime.UtcNow.ToString("O"),Segment,Raw?"raw25":"board2",seq,ms,flags,flags&1,(flags>>1)&1,Dt,l,r,z,InitialBias,DL,DR,Rate,WheelRate,Gyro,Wheel,Yaw,Bias,Pred,Innovation,Gate,K,Kb,P,C,B,Q,YawFilter.Qb,R,Nis,State,loss,bad};
            return String.Join(",",Array.ConvertAll(a,v=>Convert.ToString(v,CultureInfo.InvariantCulture)));
        }
    }

    sealed class YawFilter
    {
        public const double Qb=0.0004; // (deg/s)^2 per second, experimental
        const double CountDeg=360.0*1500/(22*30613), Ratio=32.0/160;
        uint last;
        double l0,r0,z0,reference;
        int errors,segment;
        YawPoint prev;
        public void Break(){prev=null;}
        public YawPoint Step(bool raw,uint ms,int flags,double l,double r,double z,double initial)
        {
            bool valid=(flags&2)!=0 && !Double.IsNaN(l+r+z) && !Double.IsInfinity(l+r+z);
            bool ready=raw ? (flags&4)!=0 : ms>=5500;
            double dt=unchecked(ms-last)*.001;
            bool reset=prev==null || prev.Raw!=raw || dt<=0 || dt>(raw?.24:1.25) || (raw && errors!=(flags>>3));
            var x=new YawPoint{Raw=raw,InitialBias=initial};
            if(reset || !valid || !ready)
            {
                x.State=!valid?"IMU_INVALID":!ready?"CALIBRATING":"ORIGIN";
                x.Segment=valid && ready ? ++segment : 0;
                reference=0;
                x.B=raw?4:100;
                x.P=.01;
            }
            else
            {
                x.Segment=segment;
                x.Dt=dt;
                x.DL=raw?unchecked((short)((int)l-(int)l0))*CountDeg:l-l0;
                x.DR=raw?unchecked((short)((int)r-(int)r0))*CountDeg:r-r0;
                double dw=Ratio*(x.DL-x.DR);
                double dg=raw?unchecked((int)((uint)z-(uint)z0))*(2000.0/32768*.005):z-z0;
                x.Rate=dg/dt; x.WheelRate=dw/dt;
                x.Wheel=prev.Wheel+dw; x.Gyro=prev.Gyro+dg;
                x.Bias=prev.Bias;
                double step=dg-dt*x.Bias;
                x.Pred=x.Yaw=prev.Yaw+step;
                // F=[1,-dt;0,1], H=[1,0]. Q is a spectral density scaled by elapsed time.
                x.Q=.0025*dt;
                double p=prev.P-2*dt*prev.C+dt*dt*prev.B+x.Q;
                double c=prev.C-dt*prev.B,b=prev.B+Qb*dt;
                bool still=x.DL==0 && x.DR==0;
                double sigma=still?.045:.18+.035*Math.Abs(dw);
                x.R=sigma*sigma;
                double s=p+x.R;
                x.Innovation=reference+dw-x.Pred;
                x.Nis=x.Innovation*x.Innovation/s;
                x.Gate=Math.Max(.65,4*Math.Sqrt(s));
                // Gate a SINGLE interval too, so a wheel spike never becomes a permanent reference.
                double localGate=.65+.12*Math.Abs(step)+4*dt*Math.Sqrt(prev.B);
                if(Math.Abs(dw-step)>localGate || Math.Abs(x.Innovation)>x.Gate)
                {
                    x.State="REJECT";
                    x.P=p;x.C=c;x.B=b;
                    reference=x.Pred;
                }
                else
                {
                    reference+=dw;
                    x.K=p/s;
                    // Do not teach wheelbase errors during turns to the bias state.
                    x.Kb=Math.Abs(x.WheelRate)>8?0:c/s;
                    x.Yaw+=x.K*x.Innovation;
                    x.Bias+=x.Kb*x.Innovation;
                    x.P=p*x.R/s; x.C=c*x.R/s;
                    x.B=b-2*x.Kb*c+x.Kb*x.Kb*s;
                    x.State=still?"NO_COUNTS":x.Kb==0?"TURN":"UPDATE";
                }
            }
            l0=l;r0=r;z0=z;last=ms;errors=flags>>3;
            prev=valid && ready?x:null;
            return x;
        }
    }
}
