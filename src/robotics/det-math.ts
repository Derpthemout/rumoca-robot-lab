/**
 * Roadmap B4a: engine-independent sin, cos and atan2. JavaScript engines may round Math.sin, Math.cos and Math.atan2
 * differently (Edge 158 and Node 24 differ in the last bit), so mapping results computed in a browser could not equal
 * the Node records exactly. These are ports of fdlibm 5.3 (Sun Microsystems, freely redistributable; see the notice
 * below) using only IEEE-754 double arithmetic, which JavaScript rounds identically everywhere.
 *
 * ====================================================
 * Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
 * Developed at SunPro, a Sun Microsystems, Inc. business.
 * Permission to use, copy, modify, and distribute this software is freely granted, provided that this notice
 * is preserved.
 * ====================================================
 */
const f64=new Float64Array(1),i32=new Int32Array(f64.buffer),u32=new Uint32Array(f64.buffer);
if(new Uint8Array(new Uint16Array([1]).buffer)[0]!==1)throw Error('det-math assumes a little-endian platform');
const hi=(x:number)=>{f64[0]=x;return i32[1];};
const lo=(x:number)=>{f64[0]=x;return u32[0];};
const fromWords=(h:number,l:number)=>{i32[1]=h;u32[0]=l;return f64[0];};

const S1=-1.66666666666666324348e-01,S2=8.33333333332248946124e-03,S3=-1.98412698298579493134e-04,
  S4=2.75573137070700676789e-06,S5=-2.50507602534068634195e-08,S6=1.58969099521155010221e-10;
function kernelSin(x:number,y:number,iy:number){
  const ix=hi(x)&0x7fffffff;
  if(ix<0x3e400000&&(x|0)===0)return x;
  const z=x*x,v=z*x,r=S2+z*(S3+z*(S4+z*(S5+z*S6)));
  return iy===0?x+v*(S1+z*r):x-((z*(.5*y-v*r)-y)-v*S1);
}
const C1=4.16666666666666019037e-02,C2=-1.38888888888741095749e-03,C3=2.48015872894767294178e-05,
  C4=-2.75573143513906633035e-07,C5=2.08757232129817482790e-09,C6=-1.13596475577881948265e-11;
function kernelCos(x:number,y:number){
  const ix=hi(x)&0x7fffffff;
  if(ix<0x3e400000&&(x|0)===0)return 1;
  const z=x*x,r=z*(C1+z*(C2+z*(C3+z*(C4+z*(C5+z*C6)))));
  if(ix<0x3fd33333)return 1-(.5*z-(z*r-x*y));
  const qx=ix>0x3fe90000?.28125:fromWords(ix-0x00200000,0);
  const hz=.5*z-qx,a=1-qx;
  return a-(hz-(z*r-x*y));
}

const invpio2=6.36619772367581382433e-01,pio2_1=1.57079632673412561417e+00,pio2_1t=6.07710050650619224932e-11,
  pio2_2=6.07710050630396597660e-11,pio2_2t=2.02226624879595063154e-21,pio2_3=2.02226624871116645580e-21,
  pio2_3t=8.47842766036889956997e-32;
const reduced=[0,0];
/** x mod pi/2 into `reduced` (head, tail); returns the quadrant. Arguments beyond 2^19 pi/2 are refused. */
function remPio2(x:number){
  const hx=hi(x),ix=hx&0x7fffffff;
  if(ix<0x4002d97c){
    if(hx>0){
      let z=x-pio2_1;
      if(ix!==0x3ff921fb){reduced[0]=z-pio2_1t;reduced[1]=(z-reduced[0])-pio2_1t;}
      else{z-=pio2_2;reduced[0]=z-pio2_2t;reduced[1]=(z-reduced[0])-pio2_2t;}
      return 1;
    }
    let z=x+pio2_1;
    if(ix!==0x3ff921fb){reduced[0]=z+pio2_1t;reduced[1]=(z-reduced[0])+pio2_1t;}
    else{z+=pio2_2;reduced[0]=z+pio2_2t;reduced[1]=(z-reduced[0])+pio2_2t;}
    return -1;
  }
  if(ix>0x413921fb)throw Error('det-math: angle too large for exact reduction');
  let t=Math.abs(x);
  const n=(t*invpio2+.5)|0,fn=n;
  let r=t-fn*pio2_1,w=fn*pio2_1t;
  // fdlibm skips the extra steps when a table shows no cancellation; the steps below then change nothing.
  const j=ix>>20;
  reduced[0]=r-w;
  let i=j-((hi(reduced[0])>>20)&0x7ff);
  if(i>16){
    t=r;w=fn*pio2_2;r=t-w;w=fn*pio2_2t-((t-r)-w);reduced[0]=r-w;
    i=j-((hi(reduced[0])>>20)&0x7ff);
    if(i>49){t=r;w=fn*pio2_3;r=t-w;w=fn*pio2_3t-((t-r)-w);reduced[0]=r-w;}
  }
  reduced[1]=(r-reduced[0])-w;
  if(hx<0){reduced[0]=-reduced[0];reduced[1]=-reduced[1];return -n;}
  return n;
}

export function sin(x:number){
  const ix=hi(x)&0x7fffffff;
  if(ix<=0x3fe921fb)return kernelSin(x,0,0);
  if(ix>=0x7ff00000)return x-x;
  const n=remPio2(x)&3,[a,b]=reduced;
  return n===0?kernelSin(a,b,1):n===1?kernelCos(a,b):n===2?-kernelSin(a,b,1):-kernelCos(a,b);
}
export function cos(x:number){
  const ix=hi(x)&0x7fffffff;
  if(ix<=0x3fe921fb)return kernelCos(x,0);
  if(ix>=0x7ff00000)return x-x;
  const n=remPio2(x)&3,[a,b]=reduced;
  return n===0?kernelCos(a,b):n===1?-kernelSin(a,b,1):n===2?-kernelCos(a,b):kernelSin(a,b,1);
}

const atanhi=[4.63647609000806093515e-01,7.85398163397448278999e-01,9.82793723247329054082e-01,1.57079632679489655800e+00];
const atanlo=[2.26987774529616870924e-17,3.06161699786838301793e-17,1.39033110312309984516e-17,6.12323399573676603587e-17];
const aT=[3.33333333333329318027e-01,-1.99999999998764832476e-01,1.42857142725034663711e-01,-1.11111104054623557880e-01,
  9.09088713343650656196e-02,-7.69187620504482999495e-02,6.66107313738753120669e-02,-5.83357013379057348645e-02,
  4.97687799461593236017e-02,-3.65315727442169155270e-02,1.62858201153657823623e-02];
export function atan(x:number){
  const hx=hi(x),ix=hx&0x7fffffff;
  if(ix>=0x44100000){
    if(ix>0x7ff00000||(ix===0x7ff00000&&lo(x)!==0))return x+x;
    return hx>0?atanhi[3]+atanlo[3]:-atanhi[3]-atanlo[3];
  }
  let id:number;
  if(ix<0x3fdc0000){
    if(ix<0x3e200000)return x;
    id=-1;
  } else {
    x=Math.abs(x);
    if(ix<0x3ff30000){
      if(ix<0x3fe60000){id=0;x=(2*x-1)/(2+x);}else{id=1;x=(x-1)/(x+1);}
    } else if(ix<0x40038000){id=2;x=(x-1.5)/(1+1.5*x);}else{id=3;x=-1/x;}
  }
  const z=x*x,w=z*z;
  const s1=z*(aT[0]+w*(aT[2]+w*(aT[4]+w*(aT[6]+w*(aT[8]+w*aT[10])))));
  const s2=w*(aT[1]+w*(aT[3]+w*(aT[5]+w*(aT[7]+w*aT[9]))));
  if(id<0)return x-x*(s1+s2);
  const r=atanhi[id]-((x*(s1+s2)-atanlo[id])-x);
  return hx<0?-r:r;
}

const pi_o_4=7.8539816339744827900e-01,pi_o_2=1.57079632679489655800e+00,pi=3.14159265358979311600e+00,pi_lo=1.2246467991473531772e-16;
export function atan2(y:number,x:number){
  if(Number.isNaN(x)||Number.isNaN(y))return x+y;
  const hx=hi(x),ix=hx&0x7fffffff,lx=lo(x),hy=hi(y),iy=hy&0x7fffffff,ly=lo(y);
  if(hx===0x3ff00000&&lx===0)return atan(y);
  let m=((hy>>31)&1)|((hx>>30)&2);
  if((iy|ly)===0){
    if(m<2)return y;
    return m===2?pi:-pi;
  }
  if((ix|lx)===0)return hy<0?-pi_o_2:pi_o_2;
  if(ix===0x7ff00000){
    if(iy===0x7ff00000)return [pi_o_4,-pi_o_4,3*pi_o_4,-3*pi_o_4][m];
    return [0,-0,pi,-pi][m];
  }
  if(iy===0x7ff00000)return hy<0?-pi_o_2:pi_o_2;
  const k=(iy-ix)>>20;
  let z:number;
  if(k>60){z=pi_o_2+.5*pi_lo;m&=1;}
  else if(hx<0&&k<-60)z=0;
  else z=atan(Math.abs(y/x));
  switch(m){
    case 0:return z;
    case 1:return -z;
    case 2:return pi-(z-pi_lo);
    default:return (z-pi_lo)-pi;
  }
}
