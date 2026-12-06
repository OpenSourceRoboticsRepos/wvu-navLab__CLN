% OSRR replacement for figGen.m (called at the end of figureGeneration.m).
% Headless: writes metrics and a ground-track PNG instead of interactive figures.
% Uses variables left by MAINRun.m / figureGeneration.m.
caseName = getenv('CLN_CASE'); outDir = getenv('CLN_OUT');
% proper local ENU errors w.r.t. GPS (the authors' RMSE_e/n/u are ECEF x/y/z differences)
nS = size(xyz,2);
ENUg = zeros(3,nS);
for s=1:nS
  ENUg(:,s) = xyz2enu(gpsLongerXYZ(:,s), xyzInit);
end
dE = ENU(1,:)-ENUg(1,:); dN = ENU(2,:)-ENUg(2,:); dU = ENU(3,:)-ENUg(3,:);
hor = sqrt(dE.^2 + dN.^2);
fid = fopen(fullfile(outDir, [caseName '.txt']), 'w');
for f = [1 fid]
  fprintf(f, 'CASE %-6s medHor=%.2f stdHor=%.2f maxHor=%.2f | RMSE(ECEF x,y,z as in code)=%.2f %.2f %.2f | RMSE(ENU e,n,u)=%.2f %.2f %.2f | finalHor=%.2f | zeroUpd=%d odomUpd=%d\n', ...
    caseName, medHor, stdHor, maxHor, RMSE_e, RMSE_n, RMSE_u, ...
    sqrt(mean(dE.^2)), sqrt(mean(dN.^2)), sqrt(mean(dU.^2)), hor(end), zeroUptCount, odomUptCount-1);
end
fclose(fid);
try
  graphics_toolkit('gnuplot');
  h = figure('visible','off');
  plot(ENUg(1,:), ENUg(2,:), 'k', ENU(1,:), ENU(2,:), 'r');
  axis equal; grid on; xlabel('E (m)'); ylabel('N (m)');
  legend('GPS (RTK)', ['filter ' caseName]); title(['CLN LongRunData - ' caseName]);
  print(h, fullfile(outDir, [caseName '_track.png']), '-dpng');
catch err
  disp(['[demo] plot skipped: ' err.message]);
end
