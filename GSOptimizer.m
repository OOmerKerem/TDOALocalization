function out = GSOptimizer(problem, params)

FunCost = problem.CostFunction;

step = params.step;

xmin = problem.VarMin;
xmax = problem.VarMax;
ymin = problem.VarMin;
ymax = problem.VarMax;
zmin = problem.VarMin;
zmax = problem.VarMax;

[X, Y, Z] = ndgrid(xmin:step:xmax, ymin:step:ymax, zmin:step:zmax);

cost_map = zeros(size(X));

for ix = 1:size(X,1)
    for iy = 1:size(X,2)
        for iz = 1:size(X,3)

            pos = [X(ix,iy,iz), Y(ix,iy,iz), Z(ix,iy,iz)];
            cost_map(ix,iy,iz) = FunCost(pos);

        end
    end
end

% Minimum cost noktasını bul
[minCost, idx] = min(cost_map(:));
[ix_best, iy_best, iz_best] = ind2sub(size(cost_map), idx);

BestPos = [X(ix_best,iy_best,iz_best), ...
           Y(ix_best,iy_best,iz_best), ...
           Z(ix_best,iy_best,iz_best)];

% PSOptimazor formatına uygun çıktı
out.BestSol.Position = BestPos;
out.BestSol.Cost     = minCost;
out.cost_map         = cost_map;

end
