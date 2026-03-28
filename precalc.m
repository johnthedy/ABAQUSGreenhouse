function lparamw=precalc(gparam,pload1,wload)

% Calculate Wind Load
length2=gparam(2)/gparam(3);

r=gparam(5)/(gparam(4)*2);
wcomp_a1=-0.9*wload*length2;
wcomp_a2=-0.5*wload*length2;
wcomp_a3=(-0.7-r)*wload*length2;

wcomp_b1=-pload1*length2;
wcomp_x=0;

lparamw=[wcomp_a1 wcomp_a2 wcomp_a3 wcomp_b1 wcomp_x];
