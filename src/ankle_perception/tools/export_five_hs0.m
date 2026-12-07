function export_five_hs0(modelFile, outputDir)
% 以训练的HS候选相位偏移为基准，对模板进行周期平移，HS候选=0%。
load(modelFile,'models','P');if ~isfolder(outputDir),mkdir(outputDir);end
ids={'flat','uphill','downhill','stairs_up','stairs_down'};q=(0:999)'/1000;
for k=1:5
 M=models{k};assert(~isempty(M)&&numel(M.mu)==19&&isfinite(M.offset),'模型无效');
 bank=interp1([M.phaseGrid;1],[M.meanZ;M.meanZ(1,:)],mod(q+M.offset,1),'pchip');
 f=fopen(fullfile(outputDir,[ids{k} '.model']),'w');assert(f>=0);fprintf(f,'ANKLE_PHASE_V1\n');
 fprintf(f,'%.17g ',[100 6 .8 2.5 M.initialPeriod 0]);fprintf(f,'\n');
 fprintf(f,'%.17g ',[P.phaseGain P.maxCorrection P.searchHalfWindow P.timePenalty P.confidenceScale P.minConfidence P.horizonSeconds P.periodWindow 1000]);fprintf(f,'\n');
 fprintf(f,'%.17g ',M.mu);fprintf(f,'\n');fprintf(f,'%.17g ',M.scale);fprintf(f,'\n');fprintf(f,'%.17g ',P.weights);fprintf(f,'\n');for j=1:1000,fprintf(f,'%.17g ',bank(j,:));fprintf(f,'\n');end;fclose(f);
 fprintf('%s cycles=%d offset=%.6f concentration=%.6f\n',ids{k},M.cycleCount,M.offset,M.offsetConcentration);
end
end
