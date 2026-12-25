// ═══════════════════════════════════════════════════════════
//  Workspace Engine — "which points can the tool reach?"
//
//  Fills a 3D grid outward from known-reachable poses. Every cell is
//  tested with a small IK solve that respects the joint limits and, if
//  asked, holds the tool orientation. Works for any DH arm with
//  rotating and sliding joints.
//  No DOM and no Three.js in here, so it can be tested on its own.
//  ik.js uses the same Arm solver.
// ═══════════════════════════════════════════════════════════

(function() {
  var RAD = Math.PI / 180;
  var TWO_PI = Math.PI * 2;

  // mode: 'exact' = position + full orientation
  //       'spin'  = position + tool Z direction (free to spin about it)
  //       'any'   = position only
  function Arm(joints, tcpRowMajor) {
    var n = this.n = joints.length;
    this.a = new Float64Array(n); this.d = new Float64Array(n);
    this.ca = new Float64Array(n); this.sa = new Float64Array(n);
    this.lo = new Float64Array(n); this.hi = new Float64Array(n);
    this.off = new Float64Array(n);          // zero offsets: DH theta = q + off
    this.slides = new Uint8Array(n);         // 1 = sliding joint: q is metres along d, else radians
    this.unit = new Float64Array(n);         // joint table value * unit = q
    this.free = new Uint8Array(n);           // range >= 360 deg: limit never blocks
    this.q0 = new Float64Array(n);
    for (var i = 0; i < n; i++) {
      var j = joints[i];
      this.a[i] = j.a; this.d[i] = j.d;
      this.ca[i] = Math.cos(j.alpha * RAD); this.sa[i] = Math.sin(j.alpha * RAD);
      var slides = this.slides[i] = j.type === 'P' ? 1 : 0, unit = this.unit[i] = slides ? 1 : RAD;
      this.lo[i] = j.minTheta * unit; this.hi[i] = j.maxTheta * unit;
      this.free[i] = !slides && this.hi[i] - this.lo[i] >= TWO_PI - 1e-9 ? 1 : 0;
      this.q0[i] = j.theta * unit;
      this.off[i] = (j.offset || 0) * RAD;
    }
    this.tool = tcpRowMajor;                 // [r00 r01 r02 x  r10 r11 r12 y  r20 r21 r22 z]
    this.p = new Float64Array(3);            // TCP position
    this.R = new Float64Array(9);            // TCP rotation, row-major
    this.z = new Float64Array(n * 3);        // joint axes
    this.o = new Float64Array(n * 3);        // joint origins
    this.J = new Float64Array(n * 6);
    this.A = new Float64Array(36);
    this.e = new Float64Array(6);
    this.y = new Float64Array(6);
    this.b = new Float64Array(6);
    this.dq = new Float64Array(n);
    this.w = new Uint8Array(n);
    var r = Math.hypot(tcpRowMajor[3], tcpRowMajor[7], tcpRowMajor[11]);
    for (var k = 0; k < n; k++) {
      var along = k === 0 ? 0 : Math.abs(this.d[k]);         // the first d only lifts the whole arm
      if (this.slides[k]) {
        along = k === 0 ? (this.hi[k] - this.lo[k]) / 2
                        : Math.max(Math.abs(this.d[k] + this.lo[k]), Math.abs(this.d[k] + this.hi[k]));
      }
      r += Math.hypot(this.a[k], along);
    }
    this.reach = Math.max(r, 0.01);
    this.lever = this.reach * 0.35;          // metres per radian, balances the two error types
    this.damp = 0.02;                        // step caution: higher = smaller, safer steps
    this.posErr = 0; this.oriErr = 0;        // errors at the last pose solve() looked at
  }

  Arm.prototype.fk = function(q) {
    var xx=1,xy=0,xz=0, yx=0,yy=1,yz=0, zx=0,zy=0,zz=1, px=0,py=0,pz=0;
    for (var i = 0; i < this.n; i++) {
      this.z[i*3]=zx; this.z[i*3+1]=zy; this.z[i*3+2]=zz;
      this.o[i*3]=px; this.o[i*3+1]=py; this.o[i*3+2]=pz;
      var th=this.off[i], d=this.d[i], ca=this.ca[i], sa=this.sa[i], a=this.a[i];
      if (this.slides[i]) d+=q[i]; else th+=q[i];
      var c=Math.cos(th), s=Math.sin(th);
      var nx=xx*c+yx*s, ny=xy*c+yy*s, nz=xz*c+yz*s;          // new X axis
      var mx=yx*c-xx*s, my=yy*c-xy*s, mz=yz*c-xz*s;          // Y before the twist
      px+=nx*a+zx*d; py+=ny*a+zy*d; pz+=nz*a+zz*d;
      yx=mx*ca+zx*sa; yy=my*ca+zy*sa; yz=mz*ca+zz*sa;
      zx=zx*ca-mx*sa; zy=zy*ca-my*sa; zz=zz*ca-mz*sa;
      xx=nx; xy=ny; xz=nz;
    }
    var t=this.tool, R=this.R;
    this.p[0]=px+xx*t[3]+yx*t[7]+zx*t[11];
    this.p[1]=py+xy*t[3]+yy*t[7]+zy*t[11];
    this.p[2]=pz+xz*t[3]+yz*t[7]+zz*t[11];
    for (var k=0;k<3;k++) {
      R[k]  =xx*t[k]+yx*t[4+k]+zx*t[8+k];
      R[3+k]=xy*t[k]+yy*t[4+k]+zy*t[8+k];
      R[6+k]=xz*t[k]+yz*t[4+k]+zz*t[8+k];
    }
  };

  // In-place Cholesky solve of A y = e (A is m x m, symmetric positive definite)
  function cholSolve(A, e, y, m) {
    var i, j, k, s;
    for (i = 0; i < m; i++) {
      for (j = 0; j <= i; j++) {
        s = A[i*m+j];
        for (k = 0; k < j; k++) s -= A[i*m+k] * A[j*m+k];
        if (i === j) { if (s <= 0) return false; A[i*m+i] = Math.sqrt(s); }
        else A[i*m+j] = s / A[j*m+j];
      }
    }
    for (i = 0; i < m; i++) { s = e[i]; for (k = 0; k < i; k++) s -= A[i*m+k]*y[k]; y[i] = s / A[i*m+i]; }
    for (i = m-1; i >= 0; i--) { s = y[i]; for (k = i+1; k < m; k++) s -= A[k*m+i]*y[k]; y[i] = s / A[i*m+i]; }
    return true;
  }

  // Move q until the TCP is at (tx,ty,tz) with orientation Rt. usePos=false solves orientation only.
  Arm.prototype.solve = function(q, tx, ty, tz, Rt, mode, tolPos, tolOri, maxIter, usePos) {
    var n=this.n, z=this.z, o=this.o, J=this.J, A=this.A, e=this.e, y=this.y, b=this.b, dq=this.dq, w=this.w;
    var p=this.p, R=this.R, L=this.lever, useOri = mode !== 'any';
    var off = usePos ? 0 : 3, m = (useOri ? 6 : 3) - off, prev = Infinity;
    if (m <= 0) return true;
    for (var it = 0; ; it++) {
      this.fk(q);
      var ex=0,ey=0,ez=0, wx=0,wy=0,wz=0, i, r, c2;
      if (usePos) { ex=tx-p[0]; ey=ty-p[1]; ez=tz-p[2]; }
      if (useOri) {
        if (mode === 'spin') {
          wx=R[5]*Rt[8]-R[8]*Rt[5]; wy=R[8]*Rt[2]-R[2]*Rt[8]; wz=R[2]*Rt[5]-R[5]*Rt[2];
          if (R[2]*Rt[2]+R[5]*Rt[5]+R[8]*Rt[8] < 0) {        // pointing backwards: push away from the dead spot
            var l=Math.hypot(wx,wy,wz); if (l<1e-6) { wx=1; l=1; } wx/=l; wy/=l; wz/=l;
          }
        } else {
          for (i=0;i<3;i++) {
            wx+=0.5*(R[3+i]*Rt[6+i]-R[6+i]*Rt[3+i]);
            wy+=0.5*(R[6+i]*Rt[i]  -R[i]  *Rt[6+i]);
            wz+=0.5*(R[i]  *Rt[3+i]-R[3+i]*Rt[i]);
          }
          var tr=0; for (i=0;i<9;i++) tr+=R[i]*Rt[i];
          if (tr < 1) { var l2=Math.hypot(wx,wy,wz); if (l2<1e-6) { wx=1; l2=1; } wx/=l2; wy/=l2; wz/=l2; }
        }
      }
      var pe=Math.sqrt(ex*ex+ey*ey+ez*ez), oe=Math.sqrt(wx*wx+wy*wy+wz*wz);
      this.posErr=pe; this.oriErr=oe;
      if (pe<=tolPos && oe<=tolOri) return true;
      if (it>=maxIter) return false;
      var tot=pe+L*oe;
      if (it>=3 && tot>prev*0.9) return false;               // stalled: treat as out of reach
      prev=tot;
      e[0]=ex; e[1]=ey; e[2]=ez; e[3]=L*wx; e[4]=L*wy; e[5]=L*wz;
      for (i=0;i<n;i++) {
        var zx=z[i*3],zy=z[i*3+1],zz=z[i*3+2];
        w[i]=1;
        if (this.slides[i]) {                                // moves the tool along its axis, never turns it
          J[i*6]=zx; J[i*6+1]=zy; J[i*6+2]=zz; J[i*6+3]=J[i*6+4]=J[i*6+5]=0;
          continue;
        }
        var rx=p[0]-o[i*3],ry=p[1]-o[i*3+1],rz=p[2]-o[i*3+2];
        J[i*6]=zy*rz-zz*ry; J[i*6+1]=zz*rx-zx*rz; J[i*6+2]=zx*ry-zy*rx;
        var g = mode==='spin' ? zx*R[2]+zy*R[5]+zz*R[8] : 0; // spinning about the tool axis is free
        J[i*6+3]=L*(zx-g*(mode==='spin'?R[2]:0)); J[i*6+4]=L*(zy-g*(mode==='spin'?R[5]:0)); J[i*6+5]=L*(zz-g*(mode==='spin'?R[8]:0));
      }
      var lam = 1e-6*this.reach*this.reach + this.damp*tot*tot;
      for (var pass=0; pass<=n; pass++) {
        for (r=0;r<m;r++) for (c2=0;c2<=r;c2++) {
          var s = r===c2 ? lam : 0;
          for (i=0;i<n;i++) if (w[i]) s+=J[i*6+off+r]*J[i*6+off+c2];
          A[r*m+c2]=s;
        }
        for (r=0;r<m;r++) b[r]=e[off+r];
        if (!cholSolve(A, b, y, m)) return false;
        var again=false;
        for (i=0;i<n;i++) {
          if (!w[i]) { dq[i]=0; continue; }
          var v=0; for (r=0;r<m;r++) v+=J[i*6+off+r]*y[r];
          dq[i]=v;
          // a joint already on its stop cannot help: lock it and re-solve with the rest
          if (!this.free[i] && ((q[i]>=this.hi[i]-1e-9 && v>1e-9) || (q[i]<=this.lo[i]+1e-9 && v<-1e-9))) { w[i]=0; again=true; }
        }
        if (!again) break;
      }
      var mx=0; for (i=0;i<n;i++) mx=Math.max(mx,Math.abs(dq[i])/(this.slides[i]?this.reach:1));
      var sc = mx>0.6 ? 0.6/mx : 1;
      for (i=0;i<n;i++) {
        q[i]+=dq[i]*sc;
        if (this.free[i]) { if (q[i]>this.hi[i]) q[i]-=TWO_PI; else if (q[i]<this.lo[i]) q[i]+=TWO_PI; }
        else if (q[i]>this.hi[i]) q[i]=this.hi[i]; else if (q[i]<this.lo[i]) q[i]=this.lo[i];
      }
    }
  };

  // 0 = a joint is on its stop, 1 = every joint is mid-range
  Arm.prototype.room = function(q) {
    var best=1;
    for (var i=0;i<this.n;i++) {
      if (this.free[i]) continue;
      var half=(this.hi[i]-this.lo[i])/2; if (half<1e-6) continue;
      best=Math.min(best, Math.min(q[i]-this.lo[i], this.hi[i]-q[i])/half);
    }
    return best<0?0:best;
  };

  // Box around every point the TCP can touch at any angle: [xlo,ylo,zlo, xhi,yhi,zhi].
  // From the best random poses, push one joint at a time as far as it helps.
  Arm.prototype.bounds = function() {
    var n=this.n, q=new Float64Array(n), box=[], starts=[], self=this, s, i, a, sg;
    for (s=0;s<400;s++) {
      for (i=0;i<n;i++) q[i]=s===0 ? this.q0[i] : this.lo[i]+halton(s+20,PRIMES[i%PRIMES.length])*(this.hi[i]-this.lo[i]);
      this.fk(q);
      starts.push({ q:Float64Array.from(q), p:[this.p[0],this.p[1],this.p[2]] });
    }
    function push(axis, sign, from) {
      q.set(from.q); self.fk(q);
      var best=sign*self.p[axis];
      for (var round=0; round<60; round++) {
        for (var i=0;i<n;i++) {
          if (self.hi[i]<=self.lo[i]) continue;
          var z=[self.z[i*3],self.z[i*3+1],self.z[i*3+2]];
          if (self.slides[i]) q[i]=sign*z[axis]>0 ? self.hi[i] : self.lo[i];
          else {
            var v=[self.p[0]-self.o[i*3],self.p[1]-self.o[i*3+1],self.p[2]-self.o[i*3+2]];
            var b=(axis+1)%3, c=(axis+2)%3, dot=z[0]*v[0]+z[1]*v[1]+z[2]*v[2];
            var A=sign*(v[axis]-z[axis]*dot), B=sign*(z[b]*v[c]-z[c]*v[b]);  // height when turned by t: A cos t + B sin t
            if (A*A+B*B<1e-16) continue;
            var t=Math.atan2(B,A), lo=self.lo[i]-q[i], hi=self.hi[i]-q[i];
            if (t<lo) t+=TWO_PI; else if (t>hi) t-=TWO_PI;
            if (t<lo||t>hi) t=A*Math.cos(lo)+B*Math.sin(lo) > A*Math.cos(hi)+B*Math.sin(hi) ? lo : hi;
            q[i]+=t;
          }
          self.fk(q);
        }
        var now=sign*self.p[axis];
        if (now-best<1e-6*self.reach) { best=Math.max(best,now); break; }
        best=now;
      }
      return best;
    }
    for (sg=-1; sg<=1; sg+=2) for (a=0;a<3;a++) {
      starts.sort(function(u,v){ return sg*(v.p[a]-u.p[a]); });
      var top=-Infinity;
      for (s=0;s<8;s++) top=Math.max(top, push(a,sg,starts[s*s]));           // best few, and some further down the list
      box.push(sg*top);
    }
    return box;
  };

  var PRIMES=[2,3,5,7,11,13,17,19,23,29,31,37];
  function halton(i,b){ var f=1,r=0; while(i>0){ f/=b; r+=f*(i%b); i=Math.floor(i/b);} return r; }

  // Generator: yields often so the caller can spread the work over frames. Returns the finished field.
  function* compute(opts) {
    var arm=new Arm(opts.joints, opts.tcp);
    var n=arm.n, mode=opts.mode, detail=opts.detail|0, i, k;
    arm.fk(arm.q0);
    var Rt=Float64Array.from(arm.R);
    var box=arm.bounds(), slack=0.02*arm.reach;
    for (i=0;i<3;i++) { box[i]-=slack; box[i+3]+=slack; }
    if (opts.aboveFloor) box[2]=Math.max(box[2],0);
    var h=Math.max(box[3]-box[0], box[4]-box[1], box[5]-box[2])/detail;
    // Cells line up with the current TCP, so arms that only move in a plane still land on a layer.
    var pad=2;                                                // empty rim, so every surface can close
    arm.fk(arm.q0);
    function first(t, lo) { return t-h*Math.floor((t-lo)/h+1e-9); }
    var x0=first(arm.p[0],box[0]), y0=first(arm.p[1],box[1]), z0=first(arm.p[2],box[2]);
    var nx=Math.max(1,Math.floor((box[3]-x0)/h)+1)+2*pad, ny=Math.max(1,Math.floor((box[4]-y0)/h)+1)+2*pad;
    var nz=Math.max(1,Math.floor((box[5]-z0)/h)+1)+2*pad;
    var ox=x0-h*pad, oy=y0-h*pad, oz=z0-h*pad;
    var N=nx*ny*nz, sy=nx, sz=nx*ny;
    var hit=new Uint8Array(N), Q=new Float32Array(N*n), queue=new Int32Array(N), qh=0, qt=0;
    var q=new Float64Array(n), work=0, tolP=h*0.04, tolO=0.004, count=0;
    var off=[1,-1,sy,-sy,sz,-sz];

    function inside(ix,iy,iz){ return ix>=pad&&iy>=pad&&iz>=pad&&ix<nx-pad&&iy<ny-pad&&iz<nz-pad; }
    function tryCell(v, iters) {
      var iz=(v/sz)|0, r=v-iz*sz, iy=(r/nx)|0, ix=r-iy*nx;
      if (!inside(ix,iy,iz)) return false;
      work++;
      if (!arm.solve(q, ox+ix*h, oy+iy*h, oz+iz*h, Rt, mode, tolP, tolO, iters, true)) return false;
      hit[v]=1; count++;
      for (var c=0;c<n;c++) Q[v*n+c]=q[c];
      queue[qt++]=v;
      return true;
    }

    // Seeds: the current pose, then random poses turned until the tool has the wanted orientation.
    var seeds=opts.seeds||3000;
    for (var s=0; s<=seeds; s++) {
      if (s===0) q.set(arm.q0);
      else {
        for (i=0;i<n;i++) q[i]=arm.lo[i]+halton(s+20,PRIMES[i%PRIMES.length])*(arm.hi[i]-arm.lo[i]);
        work++;
        if (mode!=='any' && !arm.solve(q,0,0,0,Rt,mode,1,tolO,25,false)) { if ((s&63)===0) yield {progress:0.0}; continue; }
        arm.fk(q);
      }
      var ix=Math.round((arm.p[0]-ox)/h), iy=Math.round((arm.p[1]-oy)/h), iz=Math.round((arm.p[2]-oz)/h);
      if (inside(ix,iy,iz)) {
        var v0=ix+iy*sy+iz*sz;
        if (!hit[v0]) tryCell(v0,10);
      }
      // Flood outward from whatever is new
      while (qh<qt) {
        var v=queue[qh++];
        for (k=0;k<6;k++) {
          var u=v+off[k];
          if (hit[u]) continue;
          for (i=0;i<n;i++) q[i]=Q[v*n+i];
          tryCell(u,8);
        }
        if ((qh&63)===0) yield {progress:Math.min(0.7, qh/(N*0.35)*0.7)};
      }
      if ((s&31)===0) yield {progress:0.7};
    }

    // Second look at joint room: offer each cell its neighbours' solutions, keep the roomiest.
    var room=new Float32Array(N), qa=new Float64Array(n);
    for (i=0;i<qt;i++) { v=queue[i]; for (k=0;k<n;k++) q[k]=Q[v*n+k]; room[v]=arm.room(q); }
    yield {progress:0.72};
    if (opts.roomSweeps) {
      var kick=Math.min(1200, seeds);
      for (s=1;s<=kick;s++) {                                 // reintroduce other elbow / wrist solutions
        for (i=0;i<n;i++) q[i]=arm.lo[i]+(0.15+0.7*halton(s+7,PRIMES[i%PRIMES.length]))*(arm.hi[i]-arm.lo[i]);
        if (mode!=='any' && !arm.solve(q,0,0,0,Rt,mode,1,tolO,25,false)) continue;
        arm.fk(q);
        ix=Math.round((arm.p[0]-ox)/h); iy=Math.round((arm.p[1]-oy)/h); iz=Math.round((arm.p[2]-oz)/h);
        if (!inside(ix,iy,iz)) continue;
        v=ix+iy*sy+iz*sz;
        if (hit[v] && arm.solve(q,ox+ix*h,oy+iy*h,oz+iz*h,Rt,mode,tolP,tolO,8,true)) {
          var rm=arm.room(q); if (rm>room[v]+0.01) { room[v]=rm; for (k=0;k<n;k++) Q[v*n+k]=q[k]; }
        }
        if ((s&31)===0) yield {progress:0.74};
      }
      for (var sw=0; sw<opts.roomSweeps; sw++) {
        for (var ii=0; ii<qt; ii++) {
          v=queue[sw&1 ? qt-1-ii : ii];
          for (k=0;k<6;k++) {
            u=v+off[k];
            if (!hit[u] || room[u]<room[v]+0.05) continue;
            for (i=0;i<n;i++) q[i]=Q[u*n+i];
            iz=(v/sz)|0; var rr=v-iz*sz; iy=(rr/nx)|0; ix=rr-iy*nx; work++;
            if (arm.solve(q,ox+ix*h,oy+iy*h,oz+iz*h,Rt,mode,tolP,tolO,6,true)) {
              rm=arm.room(q); if (rm>room[v]+0.005) { room[v]=rm; for (i=0;i<n;i++) Q[v*n+i]=q[i]; }
            }
          }
          if ((ii&63)===0) yield {progress:0.75+0.15*(sw+ii/qt)/opts.roomSweeps};
        }
      }
    }

    // Boundary: find where each edge between a reachable and an unreachable cell crosses the limit,
    // so surfaces and slices are smooth instead of blocky. f > 0 inside, 0 on the limit, < 0 outside.
    var f=new Float32Array(N).fill(-1);
    for (i=0;i<qt;i++) f[queue[i]]=1;
    for (ii=0; ii<qt; ii++) {
      v=queue[ii]; iz=(v/sz)|0; rr=v-iz*sz; iy=(rr/nx)|0; ix=rr-iy*nx;
      for (k=0;k<6;k++) {
        u=v+off[k]; if (hit[u]) continue;
        var dx=k===0?h:k===1?-h:0, dy=k===2?h:k===3?-h:0, dz=k===4?h:k===5?-h:0, t0=0, t1=1;
        if (opts.aboveFloor && k===5 && iz===pad && z0<h) { t0=t1=z0/h; }   // the floor is the edge here
        else {
          for (i=0;i<n;i++) qa[i]=Q[v*n+i];
          for (var b=0;b<4;b++) {
            var tm=(t0+t1)/2; q.set(qa); work++;
            if (arm.solve(q,ox+ix*h+dx*tm,oy+iy*h+dy*tm,oz+iz*h+dz*tm,Rt,mode,tolP*0.5,tolO,6,true)) { t0=tm; qa.set(q); } else t1=tm;
          }
        }
        var t=Math.min(0.97,Math.max(0.03,(t0+t1)/2));
        if (t<f[v]) f[v]=t;
        if (t-1>f[u]) f[u]=t-1;
      }
      if ((ii&31)===0) yield {progress:0.9+0.1*ii/qt};
    }

    return { f:f, room:room, nx:nx, ny:ny, nz:nz, ox:ox, oy:oy, oz:oz, h:h, count:count,
             work:work, mode:mode, detail:detail,
             floorLayer: opts.aboveFloor && z0<h ? pad-1 : -1,       // the shell stays open where it rests on the floor
             aboveFloor:!!opts.aboveFloor, reach:arm.reach };
  }

  // Trilinear sample of f (and of room, over reachable corners only)
  function sample(F, x, y, z, out) {
    var gx=(x-F.ox)/F.h, gy=(y-F.oy)/F.h, gz=(z-F.oz)/F.h;
    var ix=Math.floor(gx), iy=Math.floor(gy), iz=Math.floor(gz);
    if (ix<0||iy<0||iz<0||ix>=F.nx-1||iy>=F.ny-1||iz>=F.nz-1) { out[0]=-1; out[1]=0; return out; }
    gx-=ix; gy-=iy; gz-=iz;
    var v=ix+iy*F.nx+iz*F.nx*F.ny, s=0, r=0, rw=0;
    for (var c=0;c<8;c++) {
      var a=c&1, b=(c>>1)&1, d=c>>2;
      var w=(a?gx:1-gx)*(b?gy:1-gy)*(d?gz:1-gz); if (w===0) continue;
      var u=v+a+b*F.nx+d*F.nx*F.ny, fv=F.f[u];
      s+=w*fv; if (fv>0) { r+=w*F.room[u]; rw+=w; }
    }
    out[0]=s; out[1]=rw>0?r/rw:0; return out;
  }

  // Distance from (x,y,z) along (dx,dy,dz) to the edge of the reachable region
  function travel(F, x, y, z, dx, dy, dz) {
    var o=[0,0], st=F.h*0.2, t=0, max=F.reach*2.2;
    var before=sample(F,x,y,z,o)[0], last=0;
    if (before<=-0.5) return null;
    while (t<max) {
      t+=st;
      var now=sample(F,x+dx*t,y+dy*t,z+dz*t,o)[0];
      if (now<=0) return before>0 ? last+st*before/(before-now) : last;   // where it crosses zero
      last=t; before=now;
    }
    return last;
  }

  // Copy of F without the parts only one cell thick. Those are thinner than the grid can draw
  // and show up as ragged specks, so the shell leaves them out. Slices and numbers keep them.
  function withoutSlivers(F) {
    var nx=F.nx, sy=nx, sz=nx*F.ny, f=F.f, N=f.length, keep=new Uint8Array(N), all=0, kept=0, v, c;
    var block=[0,1,sy,sy+1,sz,sz+1,sz+sy,sz+sy+1];
    for (v=0; v<N-sz-sy-1; v++) {
      if (f[v]<=0) continue;
      for (c=1; c<8 && f[v+block[c]]>0; c++);
      if (c===8) for (c=0; c<8; c++) keep[v+block[c]]=1;
    }
    for (v=0; v<N; v++) if (f[v]>0) { all++; kept+=keep[v]; }
    if (kept===all || kept<all*0.5) return F;                 // nothing to trim, or the arm really is flat
    var g=new Float32Array(f);
    for (v=0; v<N; v++) if (f[v]>0 && !keep[v]) g[v]=-1;
    return Object.assign({}, F, { f:g });
  }

  // Surface nets: one vertex per boundary cell, placed at the mean of its edge crossings
  function surface(F) {
    var nx=F.nx, ny=F.ny, nz=F.nz, sy=nx, sz=nx*ny, f=F.f;
    var id=new Int32Array(nx*ny*nz).fill(-1), pos=[], idx=[], cap=[];       // cap: the face lying on the floor, counted but not drawn
    var E=[[0,1],[2,3],[4,5],[6,7],[0,2],[1,3],[4,6],[5,7],[0,4],[1,5],[2,6],[3,7]];
    for (var z=0;z<nz-1;z++) for (var y=0;y<ny-1;y++) for (var x=0;x<nx-1;x++) {
      var v=x+y*sy+z*sz, g=[f[v],f[v+1],f[v+sy],f[v+sy+1],f[v+sz],f[v+sz+1],f[v+sz+sy],f[v+sz+sy+1]], m=0;
      for (var c=0;c<8;c++) if (g[c]>0) m|=1<<c;
      if (m===0||m===255) continue;
      var px=0,py=0,pz=0,k=0;
      for (var e=0;e<12;e++) {
        var a=E[e][0], b=E[e][1], ga=g[a], gb=g[b]; if ((ga>0)===(gb>0)) continue;
        var t=ga/(ga-gb);
        px+=(a&1)+t*((b&1)-(a&1)); py+=((a>>1)&1)+t*(((b>>1)&1)-((a>>1)&1)); pz+=(a>>2)+t*((b>>2)-(a>>2)); k++;
      }
      id[v]=pos.length/3;
      pos.push(F.ox+(x+px/k)*F.h, F.oy+(y+py/k)*F.h, F.oz+(z+pz/k)*F.h);
    }
    for (z=1;z<nz-1;z++) for (y=1;y<ny-1;y++) for (x=1;x<nx-1;x++) {
      v=x+y*sy+z*sz; var s0=f[v]>0;
      [[1,sy,sz],[sy,sz,1],[sz,1,sy]].forEach(function(ax){
        if ((f[v+ax[0]]>0)===s0) return;
        var A=id[v], B=id[v-ax[1]], C=id[v-ax[1]-ax[2]], D=id[v-ax[2]];
        var to=ax[0]===sz && z===F.floorLayer ? cap : idx;
        if (s0) to.push(A,B,C,A,C,D); else to.push(A,C,B,A,D,C);
      });
    }
    var vol=0;                                                // signed tetrahedra against the origin
    var all=idx.concat(cap);
    for (var q=0;q<all.length;q+=3) {
      var i0=all[q]*3,i1=all[q+1]*3,i2=all[q+2]*3;
      vol+=pos[i0]*(pos[i1+1]*pos[i2+2]-pos[i1+2]*pos[i2+1])+pos[i0+1]*(pos[i1+2]*pos[i2]-pos[i1]*pos[i2+2])+pos[i0+2]*(pos[i1]*pos[i2+1]-pos[i1+1]*pos[i2]);
    }
    return { positions:new Float32Array(pos), index:new Uint32Array(idx), volume:Math.abs(vol)/6 };
  }

  DH.wsEngine = { Arm:Arm, compute:compute, sample:sample, travel:travel, surface:surface, withoutSlivers:withoutSlivers };
})();
