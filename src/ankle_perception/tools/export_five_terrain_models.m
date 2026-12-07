function export_five_terrain_models(model_file, output_dir)
% 将19通道全周期矩阵从编码器峰值参考平移至HS候选0%；只处理已有模型，不接触设备。
if nargin<2,error('用法: export_five_terrain_models(model_file, output_dir)');end
load(model_file,'models','P');assert(numel(models)==5 && numel(P.featureNames)==19);
if ~isfolder(output_dir),mkdir(output_dir);end
names={'flat','uphill','downhill','stairs_up','stairs_down'};q=(0:P.denseBins-1)'/P.denseBins;items=struct([]);
for k=1:5
 M=models{k};assert(~isempty(M) && M.terrain==string(names{k}));assert(isfinite(M.offset)&&isfinite(M.initialPeriod));
 assert(size(M.meanZ,2)==19 && numel(M.mu)==19 && numel(M.scale)==19 && all(M.scale>0));
 % 编码器峰值坐标中的HS偏移=offset；HS坐标q对应旧坐标mod(q+offset,1)。
 bank=interp1([M.phaseGrid;1],[M.meanZ;M.meanZ(1,:)],mod(q+M.offset,1),'pchip');assert(all(isfinite(bank),'all'));
 path=fullfile(output_dir,[names{k} '.model']);f=fopen(path,'w');assert(f>=0);guard=onCleanup(@()fclose(f));
 fprintf(f,'ANKLE_PHASE_V1\n');
 fprintf(f,'%.17g ',[P.sampleHz 6 P.periodLimits M.initialPeriod 0]);fprintf(f,'\n');
 fprintf(f,'%.17g ',[P.phaseGain P.maxCorrection P.searchHalfWindow P.timePenalty P.confidenceScale P.minConfidence P.horizonSeconds P.periodWindow P.denseBins]);fprintf(f,'\n');
 fprintf(f,'%.17g ',M.mu);fprintf(f,'\n');fprintf(f,'%.17g ',M.scale);fprintf(f,'\n');fprintf(f,'%.17g ',P.weights);fprintf(f,'\n');
 for j=1:size(bank,1),fprintf(f,'%.17g ',bank(j,:));fprintf(f,'\n');end
 clear guard;
 items(k).terrain_id=k;items(k).name=names{k};items(k).trained_cycles=M.cycleCount;items(k).hs_offset_source=M.offset;items(k).offset_concentration=M.offsetConcentration;items(k).offset_count=M.offsetCount;items(k).model_file=[names{k} '.model'];
end
manifest=struct('phase_definition','HS候选确认为0%;参考轨迹按平均候选偏移离线平移，真实HS尚未验证', ...
 'source_file',model_file,'features',{P.featureNames},'weights',P.weights,'models',items,'sample_hz',P.sampleHz,'period_limits_s',P.periodLimits);
f=fopen(fullfile(output_dir,'five_terrain_manifest.json'),'w');assert(f>=0);fprintf(f,'%s',jsonencode(manifest,PrettyPrint=true));fclose(f);
end
