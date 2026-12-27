%% 
% Loading coordinates and drawing the track 
data = readmatrix("data/Monza_raceline.csv");
x=data(:,1);
y=data(:,2);
plot(x,y);
axis equal;
%% 
% Identifying corners 
% 1. remove jitter
xs = smoothdata(x, "sgolay", 9);
ys = smoothdata(y, "sgolay", 9);

% 2. measure how the track changes
dx = gradient(xs);    dy = gradient(ys);
ddx = gradient(dx);   ddy = gradient(dy);

% 3. how sharp is each point?
k = abs(dx.*ddy - dy.*ddx) ./ (dx.^2 + dy.^2).^1.5;

% 4. colour the track by sharpness
figure
scatter(xs, ys, 10, k, "filled")
axis equal
colorbar
clim([0 0.02])

%% 
% The car and determining turn speed 
m=800; 
mu=1.6; %tire grip
cla=4.5; %down force strength
rho=1.2; % air density
g=9.81;
vtop=95; % top speed


vc=vtop*ones(size(k));
den = m*k - 0.5*rho*mu*cla;
i=den>0;
vc(i) = min(vtop,sqrt(mu*m*g ./ den(i)));

figure
scatter(xs, ys, 10, vc*3.6, "filled")   % *3.6 turns m/s into km/h
axis equal
colorbar

% distance from each point to the next
ds = hypot(diff([xs; xs(1)]), diff([ys; ys(1)]));

% start the lap at the slowest point
[~, j] = min(vc);
vc = circshift(vc, 1-j);   k = circshift(k, 1-j);
ds = circshift(ds, 1-j);
xs = circshift(xs, 1-j);   ys = circshift(ys, 1-j);

P = 750e3;  CdA = 1.4;     % engine power, air drag
drag  = @(v) 0.5*rho*CdA*v^2/m;
grip  = @(v) mu*(g + 0.5*rho*cla*v^2/m);
spare = @(v,c) sqrt(max(grip(v)^2 - (v^2*c)^2, 0));  % grip not used by turning

v = vc;
n = numel(v);
for i = 1:n-1       % forwards: accelerating
    a = min(spare(v(i),k(i)), P/(m*v(i))) - drag(v(i));
    v(i+1) = min(v(i+1), sqrt(v(i)^2 + 2*a*ds(i)));
end
for i = n:-1:1      % backwards: braking
    nx = mod(i,n) + 1;
    a = spare(v(nx),k(nx)) + drag(v(nx));
    v(i) = min(v(i), sqrt(v(nx)^2 + 2*a*ds(i)));
end

figure
scatter(xs, ys, 10, v*3.6, "filled")
axis equal
colorbar

%% 
% lap time
vn = v([2:end 1]);              % speed at the next point
lap = sum(2*ds ./ (v + vn))  
