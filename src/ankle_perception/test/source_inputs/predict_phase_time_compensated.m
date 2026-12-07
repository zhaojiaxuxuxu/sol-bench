%% 02 时间主导、相平面补偿的相位预测（离线因果回放）
% 先运行build_phase_compensation_matrix.m。本文件读取其MAT模型。
% 多传感器仅使用当前/历史样本；HS候选由2023状态机读取原始−IMU1 X。
% 每份记录只在留出的后40%时间评估，训练模板与标准化量保持固定。
% 当前相位采用参考轨迹插值匹配；未来相位按自适应周期外推。
% 指标相对“编码器周期相位”计算；HS预测时间指标相对后续算法候选，均非真实HS精度。
% 不发送任何助力指令；置信度门限只输出离线分析标志。
% 只保存矩阵/数值结果，图窗不自动保存。
% 2023作者状态机来源：https://github.com/stamstamNitzan/GaitEventDetection-Validated
% 固定版本b957839431b9e8b2ea66c4dc8cccfc71985076c1，GaitDetectionLightOnly.ino。
clear;clc;
baseDir=fileparts(mfilename('fullpath'));
modelPath=fullfile(baseDir,'phase_compensation_model.mat');
assert(isfile(modelPath),'请先运行build_phase_compensation_matrix.m生成参考矩阵');
load(modelPath,'phaseModel');C=phaseModel.config;
%% 可修改权重与预测参数（修改本节后重跑本脚本即可）
% 本轮逐项比较后选中的E23配置。各项可直接修改，0表示不参与状态匹配。
P.configurationId="E23_SelectedChannels_G050";
P.featureWeights=zeros(1,19);
P.featureWeights(1)=1;         % 编码器角度
P.featureWeights(8)=1;         % IMU1（小腿）负X角速度
P.featureWeights(17)=.5;       % IMU2（脚跟）X角速度
P.featureWeights(6)=.2;        % IMU1 Y轴加速度；其余通道保持0
% 通道顺序：1编码器；2~4 IMU1横滚/俯仰/偏航；5~7 IMU1加速度XYZ；
% 8~10 IMU1角速度−X/Y/Z；11~13 IMU2横滚/俯仰/偏航；
% 14~16 IMU2加速度XYZ；17~19 IMU2角速度XYZ。
% 示例：P.featureWeights([4 13])=0; 可忽略两颗IMU偏航角（默认未启用此示例）。
P.phaseGain=.50;               % 相平面补偿比例0~1，越大越偏重状态匹配；0=纯时间
P.maxCorrection=.10;           % 单次最大相位补偿，单位周期，.10=10%周期
P.searchHalfWindow=.20;        % 只搜索时间相位前后20%周期，限制错配
P.timePenalty=.10;             % 匹配代价中的时间偏离惩罚，越大越保守
P.confidenceScale=1.0;         % 标准化距离衰减尺度，越大置信度下降越慢
% 置信度是由标准化匹配距离构造的启发式分数，尚未标定成成功概率。
P.minConfidence=.35;           % 小于门限时不施加相平面补偿
P.enableConfidence=.60;        % 离线“允许助力候选标志”门限，不是硬件安全判据
P.periodWindow=3;              % 最近三个有效HS周期的算术平均，按用户要求
P.horizonSeconds=.10;          % 未来相位预测时距，秒
P.denseBins=1000;              % 对参考矩阵作周期pchip插值，0.1%周期分辨率
P.viewWindowSeconds=[];       % []自动选留出数据片段；也可设为[350 360]，应落在评估段内
P.showSeconds=10;              % 图中显示时长；自动选评估段稳定运行片段
assert(P.phaseGain>=0&&P.phaseGain<=1&&P.maxCorrection>=0);
assert(P.searchHalfWindow>0&&P.searchHalfWindow<.5&&P.confidenceScale>0);
assert(P.timePenalty>=0&&P.horizonSeconds>=0&&P.showSeconds>0);
assert(P.periodWindow>=1&&P.periodWindow==round(P.periodWindow));
assert(numel(P.featureWeights)==numel(phaseModel.featureNames)&& ...
 all(P.featureWeights>=0)&&any(P.featureWeights>0),'通道权重无效');
allMetrics=table();allFeatureMetrics=table();predictionResults=cell(2,1);
for r=1:2
 M=phaseModel.records{r};filePath=fullfile(baseDir,M.file);
 assert(dir(filePath).bytes==M.sourceBytes,'输入CSV大小已变化，请重新建立模型');
 D=readSensorData(filePath,C);testMask=D.t>=M.testStart;
 % 以下参考只用于评分和绘图；estimatePhase不接收refPhase或角度边界。
 [refPhase,refCycles,~]=referenceLabels(D,testMask,C);
 O=estimatePhase(D,testMask,M,P,C);
 refPhase=mod(refPhase,1);
 evaluate=testMask&isfinite(refPhase)&O.ready&isfinite(O.phaseFused);
 assert(any(evaluate),'评估段没有可评分的预测，请检查候选事件与周期范围');
 % 各特征与训练模板的偏差只用于事后诊断，禁止用评估数据自动重选权重。
 refZ=interp1([M.phaseGrid;1],[M.meanZ;M.meanZ(1,:)],refPhase(evaluate),'pchip');
 residual=(D.x(evaluate,:)-M.mu)./M.scale-refZ;
 residualRms=sqrt(mean(residual.^2,1));
 contributions=residualRms.^2.*P.featureWeights/sum(P.featureWeights);
 O.featureResidualRms=residualRms;O.featureContributions=contributions;O.featureLabels=phaseModel.featureLabels;
 diagnostic=table(repmat(M.terrain,numel(residualRms),1),phaseModel.featureLabels(:), ...
  P.featureWeights(:),residualRms(:),contributions(:),'VariableNames', ...
  {'地形','通道','匹配权重','标准化残差均方根','加权距离贡献'});
 allFeatureMetrics=[allFeatureMetrics;diagnostic]; %#ok<AGROW>
 [~,order]=sort(contributions,'descend');
 fprintf('Largest residual contributions: %s, %s, %s\n',phaseModel.featureNames{order(1:3)});
 % 未来参考在同一连续、标签有效的区间内插值，允许跨正常周期回绕，禁止跨标签缺口。
 futureRef=nan(size(D.t));
 labelRows=find(testMask&isfinite(refPhase));
 breaks=[1;find(diff(labelRows)>1|diff(D.segment(labelRows))~=0)+1;numel(labelRows)+1];
 for j=1:numel(breaks)-1
  ix=labelRows(breaks(j):breaks(j+1)-1);if numel(ix)<2,continue;end
  target=D.t(ix)+P.horizonSeconds;ok=target<=D.t(ix(end));
  futureRef(ix(ok))=interp1(D.t(ix),unwrap(refPhase(ix)*2*pi)/(2*pi),target(ok),'linear');
 end
 % 预测下一HS候选的时刻与随后真实产生的算法候选时刻对照，属于算法内部一致性。
 nextCandidate=nan(size(D.t));
 for s=unique(D.segment(testMask))'
  ix=find(testMask&D.segment==s);ev=O.acceptedHs(O.acceptedSegment==s);
  if numel(ev)<2,continue;end
  for k=1:numel(ev)-1
   rows=ix(D.t(ix)>=ev(k)&D.t(ix)<ev(k+1));nextCandidate(rows)=ev(k+1);
  end
 end
 % 当前周期时间估计与编码器周期时长比较：每个完整评分周期只取起点估计，等周期权重。
 periodErrors=[];
 for j=1:size(refCycles,1)
  row=refCycles(j,1);
  if O.ready(row)&&isfinite(O.period(row))
   periodErrors(end+1)=O.period(row)-(D.t(refCycles(j,2))-D.t(row)); %#ok<SAGROW>
  end
 end
 methods=["纯时间","时间＋相平面补偿"];
 estimates={O.phaseTime,O.phaseFused};
 for j=1:2
  err=100*wrapPhase(estimates{j}(evaluate)-refPhase(evaluate));
  absErr=sort(abs(err));p95=absErr(max(1,ceil(.95*numel(absErr))));
  future=mod(estimates{j}+P.horizonSeconds./O.period,1);
  good=evaluate&isfinite(futureRef);fe=100*wrapPhase(future(good)-mod(futureRef(good),1));
  row=table(M.terrain,methods(j),sum(evaluate),mean(abs(err)),sqrt(mean(err.^2)),p95, ...
   mean(abs(err)<=5)*100,mean(abs(err)<=10)*100,mean(abs(fe)), ...
   'VariableNames',{'地形','方法','评分点数','相位MAE_百分周期','相位RMSE_百分周期', ...
   '绝对误差P95_百分周期','误差不超过5百分周期_百分比','误差不超过10百分周期_百分比', ...
   '未来相位MAE_百分周期'});
  row.("未来评分点数")=sum(good);
  row.("周期时间MAE_秒")=mean(abs(periodErrors));
  nextGood=O.ready&isfinite(nextCandidate)&isfinite(O.nextHs);
  if j==1,nextPrediction=O.nextHsTime;else,nextPrediction=O.nextHs;end
  row.("下一算法候选时刻MAE_毫秒")=mean(abs(nextPrediction(nextGood)-nextCandidate(nextGood)))*1000;
  pair=find(evaluate(1:end-1)&evaluate(2:end)&diff(D.segment)==0&diff(D.t)<.011)+1;
  inc=wrapPhase(estimates{j}(pair)-estimates{j}(pair-1));
  row.("相位反向变化样本比例_百分比")=mean(inc< -1e-4)*100;
  row.("置信度达到补偿门限_百分比")=mean(O.confidence(evaluate)>=P.minConfidence)*100;
  allMetrics=[allMetrics;row]; %#ok<AGROW>
 end
 good=O.ready&isfinite(nextCandidate)&isfinite(O.nextHs);
 fprintf('%s：下一HS候选时间MAE（纯时间/补偿）=%.1f / %.1f ms\n', ...
  M.terrain,mean(abs(O.nextHsTime(good)-nextCandidate(good)))*1000, ...
  mean(abs(O.nextHs(good)-nextCandidate(good)))*1000);
 O.referencePhase=refPhase;O.futureReference=mod(futureRef,1);O.referenceCycles=refCycles;
 O.nextCandidate=nextCandidate;O.terrain=M.terrain;O.time=D.t;
 O.metrics=allMetrics(allMetrics.("地形")==M.terrain,:);
 O.nextCandidateMaeMs=[mean(abs(O.nextHsTime(good)-nextCandidate(good))), ...
  mean(abs(O.nextHs(good)-nextCandidate(good)))]*1000;
 predictionResults{r}=O;
 plotPrediction(D,O,M,P,evaluate);
end
writetable(allMetrics,fullfile(baseDir,'phase_prediction_metrics.csv'),'Encoding','UTF-8');
writetable(allFeatureMetrics,fullfile(baseDir,'phase_feature_diagnostics.csv'),'Encoding','UTF-8');
save(fullfile(baseDir,'phase_prediction_results.mat'),'predictionResults','allMetrics','allFeatureMetrics','P','-v7.3');
disp(allMetrics);
fprintf('数值结果已写入phase_prediction_metrics.csv和phase_prediction_results.mat。图窗未自动保存。\n');

function O=estimatePhase(D,testMask,M,P,C)
% 时间相位 = mod(训练HS相位偏移 + (当前时间-最近HS)/最近三周期均值,1)。
% 状态相位 = 时间窗口内加权状态距离+时间偏离代价最小点，再作三点插值。
% 补偿相位 = 时间相位 + 相位增益×置信度×限幅(状态相位-时间相位)。
% 下一HS预测 = 最近HS + 周期均值 - 相位补偿量×周期均值。
n=numel(D.t);fields={'phaseTime','phaseFused','phaseState','period','confidence','nextHs','nextHsTime','correction'};
for k=1:numel(fields),O.(fields{k})=nan(n,1);end
O.ready=false(n,1);O.assistAllowed=false(n,1);O.acceptedHs=[];O.acceptedSegment=[];
w=P.featureWeights(:)'/sum(P.featureWeights);
q=(0:P.denseBins-1)'/P.denseBins;
% 周期边界补一行0相位，确保相位绕回时插值连续。
bank=interp1([M.phaseGrid;1],[M.meanZ;M.meanZ(1,:)],q,'pchip');
for s=unique(D.segment(testMask))'
 ix=find(testMask&D.segment==s);if isempty(ix),continue;end
 events=runBreitmanHs(D.t(ix),D.rawGx(ix)); % 仅历史与当前信号，中心平滑不参与此检测
 eventPointer=1;lastHs=NaN;periods=[];T=M.initialPeriod;
 for row=ix(:)'
  now=D.t(row);
  if eventPointer<=numel(events)&&now>=events(eventPointer)-1e-8
   event=events(eventPointer);eventPointer=eventPointer+1;
   if isnan(lastHs)
    lastHs=event;O.acceptedHs(end+1,1)=event;O.acceptedSegment(end+1,1)=s;
   else
    duration=event-lastHs;
    if duration>=C.periodLimits(1)&&duration<=C.periodLimits(2)
     periods=[periods,duration];periods=periods(max(1,end-P.periodWindow+1):end);
     T=mean(periods);lastHs=event;
     O.acceptedHs(end+1,1)=event;O.acceptedSegment(end+1,1)=s;
    elseif duration>C.periodLimits(2)
     % 长时间没有有效HS时重新捕获；不把过长周期塞进平均队列。
     lastHs=event;periods=[];T=M.initialPeriod;
     O.acceptedHs(end+1,1)=event;O.acceptedSegment(end+1,1)=s;
    end % 太近候选不改变时间锚点
   end
  end
  if isnan(lastHs),continue;end
  age=now-lastHs;phaseTime=mod(M.hsPhaseOffset+age/T,1);
  z=(D.x(row,:)-M.mu)./M.scale;
  delta=wrapPhase(q-phaseTime);candidate=find(abs(delta)<=P.searchHalfWindow);
  stateDistance=sum((bank(candidate,:)-z).^2.*w,2);
  cost=stateDistance+P.timePenalty*(delta(candidate)/P.searchHalfWindow).^2;
  [~,j]=min(cost);best=candidate(j);fineOffset=0;
  % 对代价谷作三点二次插值，使相位不局限于离散网格。
  if j>1&&j<numel(candidate)&&candidate(j+1)-candidate(j-1)==2
   denom=cost(j-1)-2*cost(j)+cost(j+1);
   if denom>eps,fineOffset=max(-.5,min(.5,.5*(cost(j-1)-cost(j+1))/denom))/P.denseBins;end
  end
  phaseState=mod(q(best)+fineOffset,1);
  confidence=exp(-stateDistance(j)/(2*P.confidenceScale^2));
  ready=numel(periods)>=P.periodWindow&&age<=1.5*T;
  correction=0;
  if ready&&confidence>=P.minConfidence
   correction=P.phaseGain*confidence*max(-P.maxCorrection,min(P.maxCorrection,wrapPhase(phaseState-phaseTime)));
  end
  fused=mod(phaseTime+correction,1);
  % 下一个HS对应的角度相位仍是hsPhaseOffset；补偿相位转为剩余时间修正。
  nextTime=lastHs+T;nextFused=nextTime-correction*T;
  O.phaseTime(row)=phaseTime;O.phaseState(row)=phaseState;O.phaseFused(row)=fused;
  O.period(row)=T;O.confidence(row)=confidence;O.ready(row)=ready;
  O.nextHsTime(row)=nextTime;O.nextHs(row)=max(now,nextFused);O.correction(row)=correction;
  O.assistAllowed(row)=ready&&confidence>=P.enableConfidence; % 仅离线分析标志
 end
end
end

function plotPrediction(D,O,M,P,evaluate)
ix=find(evaluate);middle=ix(round(numel(ix)/2));lo=D.t(middle);hi=lo+P.showSeconds;
if ~isempty(P.viewWindowSeconds)
 assert(numel(P.viewWindowSeconds)==2&&diff(P.viewWindowSeconds)>0,'显示范围须为[起点 终点]');
 lo=P.viewWindowSeconds(1);hi=P.viewWindowSeconds(2);
 candidate=find(evaluate&D.t>=lo&D.t<=hi,1);
 assert(~isempty(candidate),'指定显示范围内没有评分数据，请选后40%的评估段');middle=candidate;
end
show=D.t>=lo&D.t<=hi&D.segment==D.segment(middle);
fig=figure('Name',char(M.terrain+"时间主导相位补偿预测"),'Color','w','Position',[70 30 1550 1100]);
tl=tiledlayout(fig,5,1,'TileSpacing','compact');axesList=gobjects(5,1);
ax=nexttile;axesList(1)=ax;yyaxis left;plot(D.t(show),D.rawAngle(show),'Color',[0 .4 .75]);ylabel('编码器读数');
yyaxis right;plot(D.t(show),D.rawGx(show),'Color',[.85 .3 .1]);ylabel('−IMU1 X（°/s）');title('当前输入与Breitman HS候选');
hs=O.acceptedHs(O.acceptedHs>=lo&O.acceptedHs<=hi);for h=hs(:)',xline(h,'r--','HandleVisibility','off');end;decorateAxes(ax);
ax=nexttile;axesList(2)=ax;
plot(D.t(show),100*[O.referencePhase(show),O.phaseTime(show),O.phaseFused(show)],'LineWidth',1);
ylim([0 100]);ylabel('当前相位（%周期）');legend('角度周期参考','纯时间','时间＋相平面','Location','eastoutside');decorateAxes(ax);
ax=nexttile;axesList(3)=ax;
plot(D.t(show),100*[O.futureReference(show),mod(O.phaseFused(show)+P.horizonSeconds./O.period(show),1)],'LineWidth',1);
ylim([0 100]);ylabel('未来相位（%周期）');title(sprintf('未来%.0f毫秒相位预测（参考仅用于事后对照）',P.horizonSeconds*1000));
legend('未来角度周期参考','未来相位预测','Location','eastoutside');decorateAxes(ax);
ax=nexttile;axesList(4)=ax;
plot(D.t(show),100*[wrapPhase(O.phaseTime(show)-O.referencePhase(show)), ...
 wrapPhase(O.phaseFused(show)-O.referencePhase(show)),O.correction(show)],'LineWidth',1);
ylabel('相位差（%周期）');legend('纯时间误差','补偿后误差','施加的补偿量','Location','eastoutside');decorateAxes(ax);
ax=nexttile;axesList(5)=ax;yyaxis left;plot(D.t(show),O.period(show),'LineWidth',1.2);ylabel('三个周期平均（秒）');
yyaxis right;plot(D.t(show),O.confidence(show),'LineWidth',1);yline(P.minConfidence,'--');ylim([0 1]);ylabel('状态匹配置信度');decorateAxes(ax);
for k=1:5,xlim(axesList(k),[lo hi]);xticks(axesList(k),ceil(lo):1:floor(hi));if k<5,axesList(k).XTickLabel=[];end;end
xlabel(axesList(end),'相对记录起点时间（秒）');linkaxes(axesList,'x');
metrics=O.metrics;
title(tl,sprintf('%s｜留出数据回放｜相位MAE：纯时间%.2f，补偿%.2f（%%周期）', ...
 M.terrain,metrics.("相位MAE_百分周期")(1),metrics.("相位MAE_百分周期")(2)),'FontName','Microsoft YaHei');
figure('Name',char(M.terrain+"相位预测指标"),'Color','w','Position',[80 60 1550 950]);
tl=tiledlayout(2,2,'TileSpacing','compact');
ax=nexttile;bar([metrics.("相位MAE_百分周期"),metrics.("相位RMSE_百分周期"),metrics.("绝对误差P95_百分周期")]');
xticks(1:3);xticklabels({'平均绝对误差','均方根误差','绝对误差95分位'});ylabel('误差（%周期）');legend('纯时间','时间＋相平面');decorateAxes(ax);
ax=nexttile;hold on;
for j=1:2
 if j==1,p=O.phaseTime;else,p=O.phaseFused;end
 e=sort(abs(100*wrapPhase(p(evaluate)-O.referencePhase(evaluate))));plot(e,(1:numel(e))'/numel(e),'LineWidth',1.3);
end
xlabel('相位绝对误差（%周期）');ylabel('累计比例');legend('纯时间','时间＋相平面','Location','southeast');decorateAxes(ax);
ax=nexttile;bar(O.nextCandidateMaeMs);xticks(1:2);xticklabels({'纯时间','时间＋相平面'});ylabel('下一候选时刻MAE（毫秒）');
title('对后续算法HS候选的时刻预测');decorateAxes(ax);
ax=nexttile;bar(O.featureContributions);xticks(1:numel(O.featureLabels));xticklabels(O.featureLabels);xtickangle(55);
ylabel('加权标准化残差平方');title('各通道与训练模板的偏差：用于调整权重');decorateAxes(ax);
title(tl,M.terrain+"：相对编码器参考的相位指标；HS候选时刻为内部一致性指标",'FontName','Microsoft YaHei');
end

function [names,labels,weights] = featureDefinition()
% 所有姿态均为设备自身绝对姿态；“绝对”不表示取abs。X仅对IMU1角速度取负。
names = {'encoder','imu1_roll_deg','imu1_pitch_deg','imu1_yaw_deg', ...
 'imu1_acc_x_mps2','imu1_acc_y_mps2','imu1_acc_z_mps2', ...
 'imu1_gyro_x_rps','imu1_gyro_y_rps','imu1_gyro_z_rps', ...
 'imu2_roll_deg','imu2_pitch_deg','imu2_yaw_deg', ...
 'imu2_acc_x_mps2','imu2_acc_y_mps2','imu2_acc_z_mps2', ...
 'imu2_gyro_x_rps','imu2_gyro_y_rps','imu2_gyro_z_rps'};
labels = ["编码器读数","IMU1横滚角","IMU1俯仰角","IMU1偏航角", ...
 "IMU1加速度X","IMU1加速度Y","IMU1加速度Z", ...
 "IMU1负X角速度","IMU1角速度Y","IMU1角速度Z", ...
 "IMU2横滚角","IMU2俯仰角","IMU2偏航角", ...
 "IMU2加速度X","IMU2加速度Y","IMU2加速度Z", ...
 "IMU2角速度X","IMU2角速度Y","IMU2角速度Z"];
% 此处权重与当前E23默认配置一致；本预测脚本实际权重请修改顶部P.featureWeights。
weights = [1, 0,0,0, 0,.2,0, 1,0,0, 0,0,0, 0,0,0, .5,0,0]; % E23：仅保留四个通道
end

function D = readSensorData(filePath,C)
[names,labels,~]=featureDefinition();
opts=detectImportOptions(filePath,'Delimiter',',','VariableNamingRule','preserve');
needed=[{'mcu_time_s','sequence','protocol_version','reserved'},names];
assert(all(ismember(needed,opts.VariableNames)),'CSV字段不完整：%s',filePath);
opts.SelectedVariableNames=needed;
A=readtable(filePath,opts);
t=double(A.mcu_time_s); t0=t(find(isfinite(t),1)); t=t-t0;
seq=double(A.sequence); x=double(A{:,names});
valid=all(isfinite(x),2)&isfinite(t)&isfinite(seq)& ...
 double(A.protocol_version)==4&double(A.reserved)==0;
valid(2:end)=valid(2:end)&diff(t)>0&diff(seq)>0;
t=t(valid); seq=seq(valid); x=x(valid,:);
assert(numel(t)>2,'没有可用采样数据');
% 角速度由CSV记录的rad/s转为度/秒；仅IMU1 X角速度翻转。
x(:,[8:10,17:19])=x(:,[8:10,17:19])*180/pi; x(:,8)=-x(:,8);
bounds=[1;find(diff(t)>.020|diff(seq)>1)+1;numel(t)+1];
D=struct('t',[],'x',[],'rawAngle',[],'rawGx',[],'segment',[], ...
 'file',filePath,'origin',t0,'duration',t(end),'labels',labels);
for s=1:numel(bounds)-1
 ix=bounds(s):bounds(s+1)-1;
 if t(ix(end))-t(ix(1))<C.minSegmentSeconds, continue; end
 % 每10ms取当前时刻之前最近一条原记录，避免借用未来样本。
 grid=(t(ix(1))+.01:.01:t(ix(end)))';
 source=interp1(t(ix),(1:numel(ix))',grid,'previous'); source=ix(source);
 xs=x(source,:); ts=grid;
 % 欧拉角仅按连续段展开，防止±180度跳变；不计算相对姿态。
 cols=[2:4,11:13]; xs(:,cols)=unwrap(xs(:,cols)*pi/180,[],1)*180/pi;
 rawAngle=xs(:,1); rawGx=xs(:,8);
 % 多通道状态特征采用因果一阶低通，Breitman仍读取未滤波rawGx。
 alpha=1-exp(-2*pi*C.featureCutoffHz/C.sampleRate);
 xf=xs;
 for k=2:size(xs,1), xf(k,:)=xf(k-1,:)+alpha*(xs(k,:)-xf(k-1,:)); end
 D.t=[D.t;ts]; D.x=[D.x;xf]; D.rawAngle=[D.rawAngle;rawAngle];
 D.rawGx=[D.rawGx;rawGx]; D.segment=[D.segment;repmat(s,numel(ts),1)];
end
assert(~isempty(D.t),'没有长度足够的连续数据段');
end

function [phase,cycles,hs] = referenceLabels(D,mask,C)
% 本函数为离线标签生成；中心平滑和后续极值只用于评分/训练，不能作为在线HS真值。
phase=nan(size(D.t)); cycles=zeros(0,3); hs=[];
segments=unique(D.segment(mask));
for s=segments(:)'
 ix=find(mask&D.segment==s);
 if numel(ix)<C.sampleRate,continue;end
 b=detectAngleCycleBoundaries(D.rawAngle(ix),C.sampleRate);
 for j=1:numel(b)-1
  duration=D.t(ix(b(j+1)))-D.t(ix(b(j)));
  if duration<C.periodLimits(1)||duration>C.periodLimits(2),continue;end
  rows=ix(b(j):b(j+1));
  phase(rows)=(D.t(rows)-D.t(rows(1)))/duration;
  cycles(end+1,:)=[rows(1),rows(end),s]; %#ok<AGROW>
 end
 hs=[hs;runBreitmanHs(D.t(ix),D.rawGx(ix))]; %#ok<AGROW>
end
end

function v=wrapPhase(v)
v=mod(v+.5,1)-.5;
end
function decorateAxes(ax)
set(ax,'FontName','Microsoft YaHei','FontSize',10,'LineWidth',.8);grid(ax,'on');box(ax,'on');
end
function boundaryIndex = detectAngleCycleBoundaries(angle, sampleRate)
    angle = angle(:);
    if numel(angle) < 5 || all(~isfinite(angle))
        boundaryIndex = zeros(0, 1);
        return;
    end
    angleSmooth = smoothdata(angle, 'movmedian', 5);
    angleSmooth = smoothdata(angleSmooth, 'movmean', 3);
    candidate = find(angleSmooth(2:end-1) <= angleSmooth(1:end-2) & ...
        angleSmooth(2:end-1) < angleSmooth(3:end)) + 1;
    if isempty(candidate)
        boundaryIndex = zeros(0, 1);
        return;
    end

    sortedAngle = sort(angleSmooth(isfinite(angleSmooth)));
    robustRange = sortedAngle(max(1, round(0.95 * numel(sortedAngle)))) - ...
        sortedAngle(max(1, round(0.05 * numel(sortedAngle))));
    minProminence = max(eps, 0.15 * robustRange);
    prominenceWindow = max(2, round(0.60 * sampleRate));
    keep = false(size(candidate));
    for k = 1:numel(candidate)
        idx = candidate(k);
        left = max(1, idx - prominenceWindow):idx;
        right = idx:min(numel(angleSmooth), idx + prominenceWindow);
        prominence = min(max(angleSmooth(left)), max(angleSmooth(right))) - angleSmooth(idx);
        keep(k) = prominence >= minProminence;
    end
    candidate = candidate(keep);
    if isempty(candidate)
        boundaryIndex = zeros(0, 1);
        return;
    end

    % 在0.8秒内出现多个候选低点时，保留最后一个低点，以周期末端的回升前低点作为边界。
    minSeparation = round(0.8 * sampleRate);
    selected = candidate(1);
    for k = 2:numel(candidate)
        if candidate(k) - selected(end) >= minSeparation
            selected(end + 1) = candidate(k); %#ok<AGROW>
        else
            selected(end) = candidate(k);
        end
    end
    boundaryIndex = selected(:);
end

function eventTimes = runBreitmanHs(time, gyroDegS)
    % 对照作者Arduino状态机：初始100 deg/s，三峰循环缓冲均值的50%动态阈值，
    % 正到负过零后，负谷后的第一个回升采样确认为HS候选；事件后跳过6次调用。
    eventTimes = zeros(0, 1);
    peakBuffer = zeros(1, 3);
    peakIndex = 1;
    peakAverage = 0;
    threshold = 100;
    msDetected = false;
    zeroCrossP2N = false;
    checkForPeak = true;
    setMsThreshold = false;
    preValue = 0;
    curValue = 0;
    preTime = NaN;
    curTime = time(1);
    sampleCounter = 0;
    firstGyro = true;
    firstHs = true;
    secondHs = true;
    firstMillis = 0;
    newMillis = 0;

    for k = 1:numel(time)
        if sampleCounter <= 5
            sampleCounter = sampleCounter + 1;
            firstGyro = false;
            curTime = time(k);
            continue;
        end
        if firstGyro
            curValue = gyroDegS(k);
            curTime = time(k);
        else
            preValue = curValue;
            preTime = curTime;
            curValue = gyroDegS(k);
            curTime = time(k);
            if curValue >= threshold
                if preValue >= curValue && checkForPeak
                    peakBuffer(peakIndex) = preValue;
                    peakIndex = mod(peakIndex, numel(peakBuffer)) + 1;
                    peakAverage = mean(peakBuffer);
                    checkForPeak = false;
                end
                if setMsThreshold
                    threshold = 0.5 * peakAverage;
                end
                msDetected = true;
                zeroCrossP2N = false;
            end
            if msDetected && preValue >= 0 && curValue <= 0
                zeroCrossP2N = true;
                msDetected = false;
            end
            if zeroCrossP2N && preValue < curValue
                zeroCrossP2N = false;
                msDetected = false;
                sampleCounter = 0;
                eventTimes(end + 1, 1) = curTime; %#ok<AGROW>
                nowMillis = round(curTime * 1000);
                if firstHs
                    firstMillis = nowMillis;
                    firstHs = false;
                elseif secondHs && firstMillis - newMillis > 350
                    newMillis = nowMillis;
                    secondHs = false;
                else
                    newMillis = nowMillis;
                    setMsThreshold = true;
                end
                checkForPeak = true;
            end
        end
        firstGyro = false;
    end
end

