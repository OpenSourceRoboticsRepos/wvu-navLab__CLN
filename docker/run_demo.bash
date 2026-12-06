#!/bin/bash
# Run the authors' Octave/MATLAB post-processing filter (MAINRun.m) on the
# bundled LongRunData.mat for several update combinations and compare the
# horizontal position error against the RTK-GPS reference.
# Env: CLN_SRC (PostProcess_Matlab dir), CLN_CASES (e.g. "ION IZNO"), CLN_OUT (/out)
set -u
SRC=${CLN_SRC:-/opt/cln_v1.0/PostProcess_Matlab}
CASES=${CLN_CASES:-"IO ION IZ IZN IZNO IZNBO"}
OUT=${CLN_OUT:-/out}
mkdir -p "$OUT"
echo "[demo] source: $SRC   cases: $CASES"
octave --version | head -1
pids=()
for c in $CASES; do
  W=/tmp/cln_$c; rm -rf "$W"; mkdir -p "$W"
  cp "$SRC"/*.m "$W"/; ln -s "$SRC"/LongRunData.mat "$W"/
  cp /cln/docker/figGen_osrr.m "$W"/figGen.m
  # gpsECEF is a MATLAB 'table' object (MCOS) that Octave cannot load: take the
  # initial ECEF position from the first RTK-GPS LLH sample instead (same point).
  sed -i 's/insXYZ(:,1)=\[gpsECEF.x(1);gpsECEF.y(1);gpsECEF.z(1)\];/insXYZ(:,1)=llh2xyz(llhGPS(:,1));/' "$W"/LongRunInit.m
  has() { [[ "$c" == *"$1"* ]] && echo true || echo false; }
  # Flags of the paper's Tables II-V (I always on). Override the switches at the end of LongRunInit.m.
  cat >> "$W"/LongRunInit.m <<EOM

%% --- OSRR override (case $c) ---
odomUpdate=$(has O); zeroUpdate=$(has Z); nonHolo=$(has N); backProp=$(has B);
gpsResults=true; contactAngle=false;
LLHcorrected=[]; LLHcorrected1=[]; LLHcorrected2=[];
% Preallocation only (no change of results): MATLAB's JIT tolerates arrays grown
% one column per IMU epoch, Octave becomes quadratic (hours) without this.
xState=cell(1,L); PStore=cell(1,L); STMStore=cell(1,L); zCtr=zeros(1,L);
s1=sig1(1); s2=sig2(1); s3=sig3(1); s4=sig4(1); s5=sig5(1); s6=sig6(1); s7=sig7(1); s8=sig8(1); s9=sig9(1);
sig1=zeros(1,L); sig2=sig1; sig3=sig1; sig4=sig1; sig5=sig1; sig6=sig1; sig7=sig1; sig8=sig1; sig9=sig1;
sig1(1)=s1; sig2(1)=s2; sig3(1)=s3; sig4(1)=s4; sig5(1)=s5; sig6(1)=s6; sig7(1)=s7; sig8(1)=s8; sig9(1)=s9;
gpsLonger=zeros(3,L); insAttCorr=zeros(3,L); insVelCorr=zeros(3,L); c1=insLLHCorr(:,1); insLLHCorr=zeros(3,L); insLLHCorr(:,1)=c1;
insXYZ(3,L)=0; TimeIMU(1,L)=0;
xyz=zeros(3,L); gpsLongerXYZ=zeros(3,L); xyz_3P=xyz; xyz3P=xyz; ENU=xyz; ENU3P=xyz; ENU_3P=xyz;
xyz3=xyz; xyz3_3P=xyz; xyz33P=xyz; ENU3=xyz; ENU33P=xyz; ENU3_3P=xyz; dPx=zeros(1,L); dPx2=zeros(1,L);
for nm={'imu_rawAX','imu_rawAY','imu_rawAZ','imu_rawGX','imu_rawGY','imu_rawGZ','imu_filtAX','imu_filtAY','imu_filtAZ','imu_filtGX','imu_filtGY','imu_filtGZ','imu_filt2AX','imu_filt2AY','imu_filt2AZ','imu_filt2GX','imu_filt2GY','imu_filt2GZ','imu_filt3AX','imu_filt3AY','imu_filt3AZ','imu_filt3GX','imu_filt3GY','imu_filt3GZ'}
  eval([nm{1} '=zeros(1,length(Ax));']);
end
EOM
  # progress line every 10000 IMU epochs (MAINRun copy only)
  sed -i '0,/^for i=2:L/s//for i=2:L\n    if mod(i,10000)==0, printf("[demo] %s epoch %d\/%d\\n", getenv("CLN_CASE"), i, L); fflush(stdout); end/' "$W"/MAINRun.m
  # MAINRun.m starts with 'clear' (and v1.0 with 'clc'); run it as is
  ( cd "$W" && CLN_CASE=$c CLN_OUT=$OUT timeout 3h octave-cli --no-gui -q --eval "more off; warning('off','all'); tic; MAINRun; printf('[demo] case %s took %.0f s\n', getenv('CLN_CASE'), toc);" > "$OUT/$c.log" 2>&1; echo "[demo] case $c exit $?" ) &
  pids+=($!)
  # at most 3 Octave processes at a time (container is capped at 3 CPUs)
  while [ "$(jobs -rp | wc -l)" -ge 3 ]; do sleep 5; done
done
wait
echo "================ results (LongRunData.mat vs RTK-GPS) ================"
ok=1
for c in $CASES; do
  if [ -f "$OUT/$c.txt" ]; then cat "$OUT/$c.txt"; grep -h "took" "$OUT/$c.log"; else echo "CASE $c FAILED:"; tail -5 "$OUT/$c.log"; ok=0; fi
done
# Paper, Table III (Rough-Terrain = LongRunData): median STD max | RMS E N U
declare -A PAPER=(
 [I]="14253 20742 68676 | 29200 6045 11334" [IO]="21.31 18.69 63.90 | 23.37 17.45 18.07"
 [ION]="30.68 16.30 56.53 | 29.23 16.94 11.65" [IONB]="30.84 16.35 55.71 | 28.92 17.06 11.97"
 [IZ]="1.77 3.13 31.40 | 4.02 1.09 2.19" [IZB]="1.55 1.23 29.75 | 2.06 0.96 0.86"
 [IZN]="0.93 0.99 4.08 | 1.46 0.73 0.92" [IZNB]="1.59 1.07 4.01 | 1.79 1.09 0.58"
 [IZO]="1.36 1.29 4.28 | 2.16 0.29 1.18" [IZBO]="1.21 1.28 4.29 | 2.13 0.32 0.90"
 [IZNO]="0.47 0.90 2.86 | 1.25 0.27 1.04" [IZNBO]="0.54 0.93 2.89 | 1.28 0.41 0.80")
echo "============ comparison with the paper (Table III, Rough-Terrain) ============"
printf "%-6s | %-38s | %s\n" case "this run: med std max | RMS(code) E N U" "paper: med std max | RMS E N U"
for c in $CASES; do
  [ -f "$OUT/$c.txt" ] || continue
  v=$(sed -E 's/.*medHor=([^ ]+) stdHor=([^ ]+) maxHor=([^ ]+) \| RMSE\(ECEF x,y,z as in code\)=([^ ]+) ([^ ]+) ([^ ]+) .*/\1 \2 \3 | \4 \5 \6/' "$OUT/$c.txt")
  printf "%-6s | %-38s | %s\n" "$c" "$v" "${PAPER[$c]:--}"
done
if [ $ok = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
