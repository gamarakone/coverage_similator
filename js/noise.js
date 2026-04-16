// js/noise.js
// Simplex Noise 3D — public domain, Stefan Gustavson
export function makeSimplex(seed) {
  const grad3 = [
    [1,1,0],[-1,1,0],[1,-1,0],[-1,-1,0],
    [1,0,1],[-1,0,1],[1,0,-1],[-1,0,-1],
    [0,1,1],[0,-1,1],[0,1,-1],[0,-1,-1],
  ];
  const p = new Uint8Array(256);
  for (let i = 0; i < 256; i++) p[i] = i;
  let s = (seed | 0) || 1;
  for (let i = 255; i > 0; i--) {
    s = (s * 1664525 + 1013904223) | 0;
    const j = (s >>> 0) % (i + 1);
    const tmp = p[i]; p[i] = p[j]; p[j] = tmp;
  }
  const perm = new Uint8Array(512);
  for (let i = 0; i < 512; i++) perm[i] = p[i & 255];
  function dot(g, x, y, z) { return g[0]*x + g[1]*y + g[2]*z; }
  function noise3(x, y, z) {
    const F3 = 1/3, G3 = 1/6;
    const sv = (x + y + z) * F3;
    const i = Math.floor(x + sv), j = Math.floor(y + sv), k = Math.floor(z + sv);
    const t = (i + j + k) * G3;
    const X0=i-t, Y0=j-t, Z0=k-t;
    const x0=x-X0, y0=y-Y0, z0=z-Z0;
    let i1,j1,k1,i2,j2,k2;
    if (x0>=y0) {
      if (y0>=z0)      {i1=1;j1=0;k1=0;i2=1;j2=1;k2=0;}
      else if (x0>=z0) {i1=1;j1=0;k1=0;i2=1;j2=0;k2=1;}
      else             {i1=0;j1=0;k1=1;i2=1;j2=0;k2=1;}
    } else {
      if (y0<z0)       {i1=0;j1=0;k1=1;i2=0;j2=1;k2=1;}
      else if (x0<z0)  {i1=0;j1=1;k1=0;i2=0;j2=1;k2=1;}
      else             {i1=0;j1=1;k1=0;i2=1;j2=1;k2=0;}
    }
    const x1=x0-i1+G3, y1=y0-j1+G3, z1=z0-k1+G3;
    const x2=x0-i2+2*G3, y2=y0-j2+2*G3, z2=z0-k2+2*G3;
    const x3=x0-1+3*G3, y3=y0-1+3*G3, z3=z0-1+3*G3;
    const ii=i&255, jj=j&255, kk=k&255;
    function gi(a,b,c){return perm[ii+a+perm[jj+b+perm[kk+c]]]%12;}
    let n0=0,n1=0,n2=0,n3=0;
    let t0=0.6-x0*x0-y0*y0-z0*z0; if(t0>=0){t0*=t0;n0=t0*t0*dot(grad3[gi(0,0,0)],x0,y0,z0);}
    let t1=0.6-x1*x1-y1*y1-z1*z1; if(t1>=0){t1*=t1;n1=t1*t1*dot(grad3[gi(i1,j1,k1)],x1,y1,z1);}
    let t2=0.6-x2*x2-y2*y2-z2*z2; if(t2>=0){t2*=t2;n2=t2*t2*dot(grad3[gi(i2,j2,k2)],x2,y2,z2);}
    let t3=0.6-x3*x3-y3*y3-z3*z3; if(t3>=0){t3*=t3;n3=t3*t3*dot(grad3[gi(1,1,1)],x3,y3,z3);}
    return 32*(n0+n1+n2+n3);
  }
  return { noise3 };
}
