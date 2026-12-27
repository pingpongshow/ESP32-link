/* A sender whose symbol clock is further off than its frequency tells, or whose frequency
 * slides during the packet. Real boards did both, and each once ruined most packets. */
#include "../modem/el_modem.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static uint64_t z=1; static double U(void){ z^=z<<13; z^=z>>7; z^=z<<17; return (z>>11)/9007199254740992.0+1e-17; }
static double G(void){ return sqrt(-2*log(U()))*cos(6.283185307179586*U()); }
static el_rx r;
static int decoded(double snr,double ppm,double dr,int cnt){
 el_modem_cfg m; el_modem_default(&m); double fs=m.fs_rx_hz,bw=m.bw_hz; int N=1024,ok=0,hdr=0; static el_iq8 b[65536];
 for(int s=0;s<cnt;s++){ z=88172645463325252ull*(uint64_t)(2*s+1)+977; for(int i=0;i<9;i++)U();
  uint8_t p[15]; for(int i=0;i<15;i++)p[i]=(uint8_t)(U()*256); el_tx t; el_tx_start(&t,&m,10,p,15);
  int np=EL_PREAMBLE,tot=np+2+3+EL_HDR_SYMS+el_payload_syms(10,15); double cf=(U()-.5)*3000-0,sp=fs/bw*(1+(-cf/m.fc_hz)+ppm*1e-6),st=9000+U()*3000,T=N*sp;
  double A=26*pow(10,snr/20)*sqrt(2.0)*sqrt(1.0), ph=U(),sg=26; /* noise power 2*sg^2 over fs; SNR over fs*/
  for(int i=0;i<65536;i++){ double x=(i-st)/T,re=sg*G(),im=sg*G(); int k=(int)floor(x);
   if(k>=0&&k<tot){ double u=(x-k)*N; int sy=0,dn=0; if(k<np)sy=0; else if(k==np)sy=384; else if(k==np+1)sy=640; else if(k<np+5)dn=1; else sy=t.sym[k-np-5];
     double q=-.5*u+.5*u*u/N+sy*u/N-(u>N-sy?u-(N-sy):0); if(dn)q=-q; double y=(x-np-2)*T/fs, d=dr/(N/bw); q+=cf*y+.5*d*y*y+ph; q*=6.283185307179586; re+=A*cos(q); im+=A*sin(q); }
   re=fmax(-127,fmin(127,re)); im=fmax(-127,fmin(127,im)); b[i].i=(int8_t)lrint(re); b[i].q=(int8_t)lrint(im); }
  el_rx_init(&r,&m,10,0,0); for(int k=0;k<65536&&!r.n_ok&&!r.n_crc;k+=64)el_rx_push(&r,b+k,64); ok+=r.n_ok>0; hdr+=r.n_header>0; }
 printf("SF10 %5.1f dB, clock off %2.0f ppm more than the frequency, sliding %3.0f Hz a symbol: %d of %d, %d headers\n",snr,ppm,dr,ok,cnt,hdr);
 return ok*100/cnt;
}
int main(void)
{
    int bad = 0;
    bad += decoded(-15, 0, 0, 60) < 95;
    bad += decoded(-15, 17, 0, 60) < 95;   /* once 17 % */
    bad += decoded(-15, -30, 0, 60) < 90;
    bad += decoded(-13, 17, 40, 60) < 90;  /* once none */
    bad += decoded(-13, 17, -40, 60) < 90;
    printf("drift: %d failed\n", bad);
    return bad != 0;
}
