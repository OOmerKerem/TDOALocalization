clc; clear; close all;

%% ------------------ PARAMETRELER ------------------
c = 3e8;   % dalga yayılım hızı (ışık/ses)
sensor_pos = [0 0 0;        % sensör 1
              1000 0 0;     % sensör 2
              0 1000 0;     % sensör 3
              0 0 1000;     % sensör 4
              1000 1000 1000]; % sensör 5

true_pos = [400 500 600];   % gerçek hedef konumu (bilinmiyor varsayılacak)

%% ------------------ GERÇEK ÖLÇÜM OLUŞTURMA ------------------
r = sqrt(sum((sensor_pos - true_pos).^2, 2));   % her sensör-hedef mesafesi
tdoa_true = (r(2:end) - r(1)) / c;              % referansa göre TDOA
noise = 1e-7 * randn(size(tdoa_true));          % ölçüm gürültüsü (opsiyonel)
tdoa_meas = tdoa_true + noise;                  % ölçülen TDOA

%% ------------------ COST FONKSİYONU ------------------
FunCost = @(pos) sum(((sqrt((pos(1)-sensor_pos(2:end,1)).^2 + ...
                              (pos(2)-sensor_pos(2:end,2)).^2 + ...
                              (pos(3)-sensor_pos(2:end,3)).^2) - ...
                         sqrt((pos(1)-sensor_pos(1,1)).^2 + ...
                              (pos(2)-sensor_pos(1,2)).^2 + ...
                              (pos(3)-sensor_pos(1,3)).^2)) / c ...
                         - tdoa_meas).^2);
%% ------------------ PSO PARAMETRELERİ ------------------

nVar = 3;
VarMin = -1000;
VarMax = 1000;

MaxIter = 100;
nPop= 50;

w = 1;
wdamp = 0.99;
c1 = 2;
c2 = 2;



%% ------------------ BASLANGIC ------------------

empty_particle.Position = [];
empty_particle.Velocity = [];
empty_particle.Cost = [];
empty_particle.Best.Position = [];
empty_particle.Best.Cost = [];

particle = repmat(empty_particle, nPop, 1);

GlobalBest.Cost = inf;

for i=1:nPop
    
    particle(i).Position = unifrnd (VarMin, VarMax, VarSize);
    particle(i).Velocity = zeros(VarSize);
    particle(i).Cost = FunCost(particle(i).Position);

    particle(i).Best.Position = particle(i).Position;
    particle(i).Best.Cost = particle(i).Cost;

    if particle(i).Cost < GlobalBest.Cost
        GlobalBest = particle(i).Best;
    end

end

BestCosts = zeros(MaxIter, 1);
BestPositions = zeros(MaxIter, 3);

%% ------------------ ANA DÖNGÜ------------------
for j = 1:MaxIter

    for i = 1:nPop

        particle(i).Velocity = w*particle(i).Velocity ...
            + c1*rand(VarSize).*(particle(i).Best.Position-particle(i).Position)...
            + c2*rand(VarSize).*(GlobalBest.Position-particle(i).Position);

        particle(i).Position = particle(i).Position + particle(i).Velocity;
        particle(i).Cost = FunCost(particle(i).Position);

        if particle(i).Cost < particle(i).Best.Cost
                particle(i).Best.Position = particle(i).Position;
                particle(i).Best.Cost = particle(i).Cost;

                if particle(i).Best.Cost < GlobalBest.Cost
                    GlobalBest = particle(i).Best;
                end
        end
    end

    BestCosts(j) = GlobalBest.Cost;
    BestPositions(j) = GlobalBest.Position;
    
    if ShowIterInfo
        disp(['Iteration ' num2str(j) ': Best Cost= ' num2str(BestCosts(j))]);
    end
    w = w * wdamp;

end



