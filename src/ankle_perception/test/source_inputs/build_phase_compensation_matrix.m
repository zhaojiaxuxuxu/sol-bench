%% 01 建立多传感器相平面补偿参考矩阵
% 运行顺序：先运行本文件，再运行predict_phase_time_compensated.m。
% 输入：同目录两份原CSV；记录1=平地，记录2=上坡，IMU1=小腿，IMU2=脚跟。
% 输出phase_compensation_model.mat；图窗只显示，不自动保存FIG/PNG。
% 模型是“相位×19通道”的参考状态矩阵，不是机械控制增益矩阵。
% 相位0定义为编码器周期低点；它是角度波形参考，不等同压力鞋垫HS真值。
% 2023作者状态机来源：https://github.com/stamstamNitzan/GaitEventDetection-Validated
% 固定版本b957839431b9e8b2ea66c4dc8cccfc71985076c1，GaitDetectionLightOnly.ino。
clear;clc;
baseDir=fileparts(mfilename('fullpath'));
%% 可修改参数（修改后应重新运行两个脚本）
C.sampleRate=100;             % Hz，保持100以复用2023状态机的采样口径
C.featureCutoffHz=6;          % 状态特征因果低通截止Hz；不作用于Breitman输入
C.minSegmentSeconds=5;        % 更短连续段不用于建模
C.periodLimits=[.8 2.0];      % 编码器参考完整周期有效范围，秒
C.trainFraction=.60;          % 每条记录前60%时间建模，后40%留作评估
C.splitGuardSeconds=2;        % 训练/评估交界留空，避免平滑邻域重叠
C.phaseBins=200;              % 一个周期的参考插值网格数
[names,labels,featureWeights]=featureDefinition(); % 可修改各通道权重见文件末尾
files={'stm32_usb_v4_20261023_101420.csv','stm32_usb_v4_20261023_103725.csv'};
terrains=["平地","上坡"];
phaseModel=struct('config',C,'featureNames',{names},'featureLabels',labels, ...
 'featureWeights',featureWeights,'phaseDefinition',"编码器低点为0%，下一低点为100%", ...
 'sourceAlgorithm',"Breitman 2023 Arduino b957839431b9e8b2ea66c4dc8cccfc71985076c1", ...
 'records',{{}},'createdAt',char(datetime('now')));
phaseModel.defaultConfigurationId="E23_SelectedChannels_G050";
for r=1:2
 fprintf('正在建立%s参考矩阵...\n',terrains(r));
 D=readSensorData(fullfile(baseDir,files{r}),C);
 split=D.duration*C.trainFraction;
 trainMask=D.t<=split-C.splitGuardSeconds;
 [phase,cycles,hs]=referenceLabels(D,trainMask,C);
 assert(size(cycles,1)>=5,'训练完整周期少于5个，检查编码器与参数');
 grid=(0:C.phaseBins-1)'/C.phaseBins;
 cube=nan(C.phaseBins,numel(names),size(cycles,1));
 for j=1:size(cycles,1)
  rows=cycles(j,1):cycles(j,2); p=(D.t(rows)-D.t(rows(1)))/(D.t(rows(end))-D.t(rows(1)));
  cube(:,:,j)=interp1(p,D.x(rows,:),grid,'pchip');
 end
 trainX=D.x(isfinite(phase)&trainMask,:);
 mu=mean(trainX,1);scale=std(trainX,0,1);scale(scale<1e-9)=1;
 meanRaw=mean(cube,3);stdRaw=std(cube,0,3);meanZ=(meanRaw-mu)./scale;
 % HS时间锚点与角度相位0的偏移只在训练段标定；不使用评估段角度信息。
 offsets=[];
 for k=1:numel(hs)
  [dt,idx]=min(abs(D.t-hs(k)));
  if dt<=.011&&isfinite(phase(idx)),offsets(end+1)=mod(phase(idx),1);end %#ok<SAGROW>
 end
 assert(~isempty(offsets),'训练段无法估计HS候选对应的角度相位偏移');
 hsOffset=mod(atan2(mean(sin(2*pi*offsets)),mean(cos(2*pi*offsets)))/(2*pi),1);
 durations=D.t(cycles(:,2))-D.t(cycles(:,1));
 M=struct('terrain',terrains(r),'file',files{r},'sourceBytes',dir(fullfile(baseDir,files{r})).bytes, ...
  'splitTime',split,'testStart',split+C.splitGuardSeconds,'phaseGrid',grid, ...
  'meanRaw',meanRaw,'stdRaw',stdRaw,'meanZ',meanZ,'mu',mu,'scale',scale, ...
  'compensationMatrix',[grid,meanZ],'rawMatrix',[grid,meanRaw], ...
  'trainCycleCount',size(cycles,1),'initialPeriod',mean(durations), ...
  'hsPhaseOffset',hsOffset,'trainCycleTimes',[D.t(cycles(:,1)),D.t(cycles(:,2))]);
 phaseModel.records{r}=M;
 figure('Name',char(terrains(r)+"多传感器参考矩阵"),'Color','w','Position',[60 50 1550 950]);
 tl=tiledlayout(2,2,'TileSpacing','compact');
 ax=nexttile;imagesc(grid*100,1:numel(names),meanZ');yticks(1:numel(names));yticklabels(labels);
 xlabel('角度参考相位（%周期）');title('标准化多传感器补偿参考矩阵');colorbar;decorateAxes(ax);
 ax=nexttile;hold on;
 for j=1:min(25,size(cube,3)),plot(cube(:,1,j),cube(:,8,j),'Color',[.82 .82 .82]);end
 scatter(meanRaw(:,1),meanRaw(:,8),22,grid*100,'filled');plot(meanRaw(:,1),meanRaw(:,8),'k-');
 xlabel('编码器角度读数（原始单位）');ylabel('−IMU1 X角速度（°/s）');
 title('状态投影：周期轨迹与平均参考轨迹');cb=colorbar;ylabel(cb,'角度参考相位（%）');decorateAxes(ax);
 ax=nexttile;plot(grid*100,meanRaw(:,[8,17]),'LineWidth',1.2);
 xlabel('角度参考相位（%周期）');ylabel('角速度（°/s）');legend('IMU1 −X','IMU2 X','Location','best');
 title('两颗IMU的X角速度参考曲线（未假设IMU2同轴同号）');decorateAxes(ax);
 ax=nexttile;bar(featureWeights);xticks(1:numel(names));xticklabels(labels);xtickangle(55);
 ylabel('匹配权重');title('各通道权重：标准化后参与距离计算');decorateAxes(ax);
 title(tl,sprintf('%s｜训练周期%d个｜HS候选相位偏移%.2f%%',terrains(r), ...
  size(cycles,1),hsOffset*100),'FontName','Microsoft YaHei');
 fprintf('%s：训练周期%d，初始周期%.3fs，HS候选角度相位偏移%.2f%%\n', ...
  terrains(r),size(cycles,1),M.initialPeriod,hsOffset*100);
end
modelPath=fullfile(baseDir,'phase_compensation_model.mat');
save(modelPath,'phaseModel','-v7.3');
fprintf('参考矩阵已保存：%s\n图窗不自动保存。\n',modelPath);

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
% 下列19项顺序与names严格对应。当前采用E23：编码器1、小腿负X角速度1、脚跟X角速度0.5、IMU1 Y加速度0.2。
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

