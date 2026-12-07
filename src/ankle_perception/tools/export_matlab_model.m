function export_matlab_model(sourceDir, outputDir, dataDir)
% Read-only access to original MAT/CSV; writes only into outputDir.
if nargin<3,dataDir=sourceDir;end
load(fullfile(sourceDir,'phase_compensation_model.mat'),'phaseModel');
config=jsondecode(fileread(fullfile(sourceDir,'current_phase_configuration.json')));
C=phaseModel.config;
P.featureWeights=config.feature_weights(:)'; P.phaseGain=config.phase_gain;
P.maxCorrection=.10; P.searchHalfWindow=.20; P.timePenalty=.10;
P.confidenceScale=1; P.minConfidence=.35; P.enableConfidence=.60;
P.periodWindow=3; P.horizonSeconds=.10; P.denseBins=1000;
assert(C.sampleRate==100 && numel(P.featureWeights)==19);
if ~isfolder(outputDir),mkdir(outputDir);end
testDir=fullfile(outputDir,'..','test','data');if ~isfolder(testDir),mkdir(testDir);end
for r=1:numel(phaseModel.records)
 M=phaseModel.records{r}; if r==1,key='flat';else,key='uphill';end
 q=(0:P.denseBins-1)'/P.denseBins;
 bank=interp1([M.phaseGrid;1],[M.meanZ;M.meanZ(1,:)],q,'pchip');
 path=fullfile(outputDir,[key '.model']); f=fopen(path,'w');assert(f>=0);
 fprintf(f,'ANKLE_PHASE_V1\n');
 fprintf(f,'%.17g ',[C.sampleRate C.featureCutoffHz C.periodLimits M.initialPeriod M.hsPhaseOffset]);fprintf(f,'\n');
 fprintf(f,'%.17g ',[P.phaseGain P.maxCorrection P.searchHalfWindow P.timePenalty P.confidenceScale P.minConfidence P.horizonSeconds P.periodWindow P.denseBins]);fprintf(f,'\n');
 fprintf(f,'%.17g ',M.mu);fprintf(f,'\n');fprintf(f,'%.17g ',M.scale);fprintf(f,'\n');
 fprintf(f,'%.17g ',P.featureWeights);fprintf(f,'\n');
 for k=1:size(bank,1),fprintf(f,'%.17g ',bank(k,:));fprintf(f,'\n');end
 fclose(f);
 D=readSensorData(fullfile(dataDir,M.file),C); testMask=D.t>=M.testStart;
 O=estimatePhase(D,testMask,M,P,C);
 % Raw sampled features are reconstructed from source using the same previous
 % sample indices; compare C++ preprocessing independently of phase inference.
 A=readtable(fullfile(dataDir,M.file),'VariableNamingRule','preserve');
 origin=double(A.mcu_time_s(1)); rawTime=double(A.mcu_time_s)-origin;
 f=fopen(fullfile(testDir,[key '_preprocess.csv']),'w');
 sourceIndex=interp1(rawTime,(1:numel(rawTime))',D.t,'previous');
 raw=double(A{sourceIndex,phaseModel.featureNames});
 raw(:,[8:10 17:19])=raw(:,[8:10 17:19])*180/pi;raw(:,8)=-raw(:,8);
 v=[D.segment raw D.x];
 format=[repmat('%.17g,',1,size(v,2)-1) '%.17g\n'];
 fprintf(f,format,v');
 fclose(f);
 rawEvents=[];
 for seg=unique(D.segment(testMask))'
  ix=find(testMask & D.segment==seg);
  rawEvents=[rawEvents;runBreitmanHs(D.t(ix),D.rawGx(ix))]; %#ok<AGROW>
 end
 rows=find(testMask); f=fopen(fullfile(testDir,[key '_golden.csv']),'w');
 % segment,time,19 filtered features,rawGx,ready,HS,8 numerical estimates
 for row=rows(:)'
  hs=any(abs(rawEvents-D.t(row))<1e-8);
  v=[D.segment(row) D.t(row) D.x(row,:) D.rawGx(row) O.ready(row) hs ...
   O.phaseTime(row) O.phaseState(row) O.phaseFused(row) O.period(row) ...
   O.confidence(row) O.correction(row) O.nextHs(row)];
  fprintf(f,'%.17g,',v(1:end-1));fprintf(f,'%.17g\n',v(end));
 end
 fclose(f);
end
manifest=struct('configuration',config,'config',C,'features',{phaseModel.featureNames}, ...
 'phase_definition',phaseModel.phaseDefinition,'source_algorithm',phaseModel.sourceAlgorithm);
f=fopen(fullfile(outputDir,'model_manifest.json'),'w');fprintf(f,'%s',jsonencode(manifest,PrettyPrint=true));fclose(f);
end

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

