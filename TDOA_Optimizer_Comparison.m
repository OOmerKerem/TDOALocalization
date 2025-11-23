clc; clear; close all;

%% ------------------ PARAMETRELER ------------------
c = 3e8;   % dalga yayılım hızı (ışık/ses)
sensor_pos = [0 0 0;
              1000 0 0;
              0 1000 0;
              0 0 1000;
              1000 1000 1000];

true_pos = [424 581 366];   % gerçek hedef konumu 

MC_Trial = 500;
Estimations_PSO = zeros(MC_Trial,3);
Estimations_Grid = zeros(MC_Trial,3);

TimePSO  = zeros(MC_Trial,1);
TimeGRID = zeros(MC_Trial,1);

%% ------------------ OPTİMİZER PARAMETRELERİ ------------------
problem.nVar = 3;
problem.VarMin = 0;
problem.VarMax = 1000;

params.MaxIter = 40;
params.nPop= 20;

params.w = 1;
params.wdamp = 0.99;
params.c1 = 2;
params.c2 = 2;

params.step = 50;

% Clerk and Kennedy Constriction of Coefficients
% kappa = 1;
% phi1 = 2.05;
% phi2 = 2.05;
% phi = phi1 + phi2;
% 
% chi = 2*kappa/abs(2-phi-sqrt(phi^2-4*phi));
%
% params.w = chi;
% params.wdamp = 1;
% params.c1 = chi*phi1;
% params.c2 = chi*phi2;
 
params.ShowIterInfo = false;


%% ------------------ MonteCarlo ------------------
for mc = 1:MC_Trial

    r = sqrt(sum((sensor_pos - true_pos).^2, 2));   % her sensör-hedef mesafesi
    tdoa_true = (r(2:end) - r(1)) / c;              % referansa göre TDOA
    noise = 1e-7 * randn(size(tdoa_true));          % ölçüm gürültüsü (opsiyonel)
    tdoa_meas = tdoa_true + noise;                  % ölçülen TDOA
    
    FunCost = @(pos) sum(((sqrt((pos(1)-sensor_pos(2:end,1)).^2 + ...
                                  (pos(2)-sensor_pos(2:end,2)).^2 + ...
                                  (pos(3)-sensor_pos(2:end,3)).^2) - ...
                             sqrt((pos(1)-sensor_pos(1,1)).^2 + ...
                                  (pos(2)-sensor_pos(1,2)).^2 + ...
                                  (pos(3)-sensor_pos(1,3)).^2)) / c ...
                             - tdoa_meas).^2);
    
    problem.CostFunction = FunCost;
    
    t1 = tic;
    outPSO = PSOptimazor(problem, params); 
    TimePSO(mc) = toc(t1);
    
    Estimations_PSO(mc,:) = outPSO.BestSol.Position;
    
    t2 = tic;
    outGrid = GSOptimizer(problem, params);
    TimeGRID(mc) = toc(t2);
    Estimations_Grid(mc,:) = outGrid.BestSol.Position;



end

%% ------------------ RMSE HESABI ------------------
PSO_err  = sqrt(sum((Estimations_PSO  - true_pos).^2, 2));
Grid_err = sqrt(sum((Estimations_Grid - true_pos).^2, 2));

RMSE_PSO  = sqrt(mean(PSO_err.^2));
RMSE_Grid = sqrt(mean(Grid_err.^2));

%% ------------------ ZAMAN İSTATİSTİKLERİ ------------------
TotalTime_PSO  = sum(TimePSO);
TotalTime_GRID = sum(TimeGRID);

AvgTime_PSO  = mean(TimePSO);
AvgTime_GRID = mean(TimeGRID);

fprintf("\n========== SONUÇLAR ==========\n");
fprintf("PSO RMSE          : %.4f km\n", RMSE_PSO);
fprintf("Grid RMSE         : %.4f km\n", RMSE_Grid);
fprintf("\nToplam PSO Süresi : %.4f saniye\n", TotalTime_PSO);
fprintf("Toplam Grid Süresi: %.4f saniye\n", TotalTime_GRID);
fprintf("Ortalama PSO Süresi  : %.6f saniye\n", AvgTime_PSO);
fprintf("Ortalama Grid Süresi : %.6f saniye\n", AvgTime_GRID);


%% ------------------ 3D GRAFİK ------------------
figure; hold on; grid on; axis equal;

scatter3(sensor_pos(:,1), sensor_pos(:,2), sensor_pos(:,3), 80, "red", "filled");

scatter3(Estimations_PSO(:,1), Estimations_PSO(:,2), Estimations_PSO(:,3), ...
         40, "blue", "filled", "MarkerFaceAlpha",0.4);

scatter3(Estimations_Grid(:,1), Estimations_Grid(:,2), Estimations_Grid(:,3), ...
         40, "magenta", "filled", "MarkerFaceAlpha",0.4);

scatter3(true_pos(1), true_pos(2), true_pos(3), 150, "green", "filled");

legend("Sensörler","PSO Tahminleri","Grid Search Tahminleri","Gerçek Konum");
xlabel("X (km)"); ylabel("Y (km)"); zlabel("Z (km)");
title("PSO + GRID SEARCH 3D TDOA LOCALIZATION");

view(45,25);



