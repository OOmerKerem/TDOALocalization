function out = PSOptimazor(problem, params)
%% ------------------ PSO PARAMETRELERİ ------------------
FunCost = problem.CostFunction;    %Çözülmesi hedeflenen cost fonksiyonu

nVar = problem.nVar;                    %Çözülmesi beklenen problemin değişken sayısı
VarSize = [1 nVar];

VarMin = problem.VarMin;                %Optimum çözümün arandığı min sınır
VarMax = problem.VarMax;                %Optimum çözümün arandığı max sınır

MaxVelocity = 0.2*(VarMax-VarMin);      %Parçacık Maksimum hız
MinVelocity = -MaxVelocity;             %Parçacık Minimum hız

MaxIter = params.MaxIter;               %Döngüyü durduracak iterasyon sayısı
nPop= params.nPop;                      %Arama yapacak partikül sayısı 
w = params.w;                           %Inertia katsayısı
wdamp = params.wdamp;                   %Inertia damping katsayısı
c1 = params.c1;                         %Pbest yönelim katsayısı
c2 = params.c2;                         %Gbest yönelim katsayısı

ShowIterInfo = params.ShowIterInfo;     %Iterasyon bilgilerini göstermek için flag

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


%% ------------------ ANA DÖNGÜ------------------
for j = 1:MaxIter

    for i = 1:nPop

        particle(i).Velocity = w*particle(i).Velocity ...
            + c1*rand(VarSize).*(particle(i).Best.Position-particle(i).Position)...
            + c2*rand(VarSize).*(GlobalBest.Position-particle(i).Position);

        particle(i).Position = particle(i).Position + particle(i).Velocity;
        
        %Position Bounding
        particle(i).Position = max (particle(i).Position, VarMin);
        particle(i).Position = min (particle(i).Position, VarMax);

        %Velocity Bounding
        particle(i).Velocity = max (particle(i).Velocity, MinVelocity);
        particle(i).Velocity = min (particle(i).Velocity, MaxVelocity);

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

    
    if ShowIterInfo
        disp(['Iteration ' num2str(j) ': Best Cost= ' num2str(BestCosts(j))]);
    end
    w = w * wdamp;

end

out.pop = particle;
out.BestSol = GlobalBest;
out.BestCosts = BestCosts;

end