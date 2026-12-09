% This script performs the Dynamic Network Loading procedure based on the
% DAE system formulation of the LWR-based network model.
%
% CORRECTED VERSION: the loading is the corrected DYNAMIC_NETWORK_LOADING.m of the DUE folders,
% included at the end of this script as the local function corrected_loading. The original loading
% released vehicles that were not there and changed their destinations, and it could put more vehicles
% on a link than fit; see CORRECTIONS.md at the top of this repository. The inputs, the saved file and its
% variables are as before, so OPEN_NETWORK_GUI works as before. Needs MATLAB R2016b or later.
%
% Notes and assumptions:
% - Free flow time and kinematic wave TIME are multiples
% of dt (if not in data, then modified before simulating)
% - Sources and sinks represented at OD nodes by means of virtual link
% - All units in SI i.e. meters, seconds and vehicles
%
% DOCUMENTATION AND CITE AS: 
%        Han,K., Eve,G., Friesz,T.L. (2019) Computing Dynamic User Equilibria on
%        Large-Scale Networks with Software Implementation. Networks and Spatial
%        Economics, https://doi.org/10.1007/s11067-018-9433-y
% 
% *****************************************
% Developed by Gabriel Eve and Ke Han, 2018
% *****************************************

clear


%% DATA INPUT

nt = 100;      % must be >= to number of time steps in departure rate data


% PROVIDE FILEPATH FOR PROCESSED NETWORK DATA (_pp.mat)
processedDataFile = [cd, '/Braess8_pp.mat'];
load(processedDataFile)
fprintf('Processed data loaded from:      %s\n', processedDataFile)

% PROVIDE FILEPATH FOR DEPARTURE RATES (_dep.mat)

departureRatesFile = [cd, '/Braess_dep.mat'];
load(departureRatesFile, 'pathDepartures', 'dt')
fprintf('Departure rate data loaded from: %s\n', departureRatesFile)


%% COMPUTATION

tic % timer
[path.travelTime, out] = corrected_loading(pathDepartures, nt, dt, processedDataFile, true);
timeElapsed = toc;
fprintf('\tTime elapsed: %6.2fs\n', timeElapsed)


%% OUTPUTS (the variables the GUI reads, as the original script saved them)

nt = size(path.travelTime, 2);                  % the loading extends nt to the departure data if needed
t = 0:dt:(nt-1)*dt;                             % [s] time vector
link = out.link;                                % with Nup, Ndn, Qin, Qout, density, jamDensity
source = out.source;                            % with Nup, Ndn, Qin, Qout
sink = out.sink;                                % with Nup, Qin


%% Save to file

% save output data with name format 'network_out.mat'
dir = [cd, '/', fileName, '_out.mat'];
save(dir, 'networkName', 'link', 'node', 'source', 'sink', 'path', 'pathList', 'nt', 't')
fprintf('Outputs saved to:          %s\n', dir)


%% THE CORRECTED LOADING (the code of DYNAMIC_NETWORK_LOADING.m in the DUE folders)
function [delay, out] = corrected_loading(pathDepartures, nt, dt, processedDataFile, verbose)
% Dynamic network loading, corrected version.
%
% Drop-in replacement for DYNAMIC_NETWORK_LOADING.m of the DTA package: same inputs, same first output,
% so MAIN.m and DUE_solver.m need no change. Based on the original by Gabriel Eve and Ke Han (2018):
%        Han,K., Eve,G., Friesz,T.L. (2019) Computing Dynamic User Equilibria on
%        Large-Scale Networks with Software Implementation. Networks and Spatial
%        Economics, https://doi.org/10.1007/s11067-018-9433-y
%
%   pathDepartures   [paths x steps] path departure rates [veh/s]
%   nt               number of time steps to simulate (at least the steps of pathDepartures)
%   dt               time step [s]
%   processedDataFile  *_pp.mat written by CREATE_NETWORK_PROPERTIES.m
%   verbose          (optional, default true) print progress as the original does
%   delay            [paths x nt] path travel time of a vehicle departing at the start of each step [s]
%   out              (optional) link, source and sink counts and flows as in the original, and
%                    out.arrived [paths x nt]: the trip is over before the end of the simulation
%
% The model is the paper's: equations (3.15)-(3.23) with the package's signal shares. The original
% evaluates them once at the start of a time step and uses the result for the whole step. With long
% steps that moves vehicles that are not there, sends vehicles to other destinations and can put more
% vehicles on a link than fit. Corrected (line numbers of the original file in the Nguyen and Braess
% folders of the package; one less in the Sioux Falls, Anaheim and Chicago Sketch folders):
%
%  (1) EARLY RELEASE, lines 101-105 and 119-122. "Some vehicles are waiting" released a whole step of
%      vehicles at capacity, also if fewer were there.
%      Now only vehicles that have reached the end of the link by the end of the step can leave.
%  (2) ROUTE SHARES, lines 140-161 and 171-176. All vehicles leaving in a step got the route shares of
%      the one group that was at the front when the step started.
%      Now the groups leave one after the other in the order they entered, each under the same
%      junction rule as before with its own shares, and every vehicle stays on its path.
%  (3) OVERFILLING, lines 112-115. "Some room is left" let in a whole step of vehicles at capacity.
%      Now a link takes in what fits by the end of the step.
%  (4) READING TRAVEL TIMES, lines 210-257. The time on every link was rounded to whole steps, and
%      vehicles stuck at the end of the simulation were given times that are too short.
%      Now times are interpolated between steps (equations 3.13-3.14). A trip that is not over by the
%      end gets the earliest time it can still make.
%
% (1) and (3) are the sending and receiving flows of the link transmission model, which the paper names
% as the discrete form of its equations (section 3.3). With smaller time steps this version converges
% to the solution of the equations; see CORRECTIONS.md at the top of this repository.

if nargin < 5, verbose = true; end
progress = verbose && exist('dispstat', 'file') == 2;   % the network folders carry dispstat.m

%% DATA INPUT
% the network is kept between calls: the DUE solver loads the same one in every iteration
persistent cacheKey N
d = dir(processedDataFile);
key = sprintf('%s|%d|%.9f', processedDataFile, d.bytes, d.datenum);
if ~strcmp(key, cacheKey)
    N = prepare(load(processedDataFile));
    cacheKey = key;
end
link = N.link; source = N.source; sink = N.sink; path = N.path;
if verbose, fprintf('Processed data loaded from:      %s\n', processedDataFile), end

%% INITIALIZING VARIABLES
if any(link.FFT < dt)
    if verbose, warning('dt > the minimum link free-flow time\ndt = %1.5f, fft_min = %1.5f', dt, min(link.FFT)), end
end
nt_departures = size(pathDepartures,2);
if nt < nt_departures
    nt = nt_departures;
elseif nt > nt_departures
    pathDepartures(1,nt) = 0;
end

% round free flow times to multiples of dt and update link lengths accordingly (as in the original)
link.FFT_mod = round(link.FFT / dt) * dt;
link.FFT_mod(link.FFT_mod == 0) = dt;
link.length_mod = link.FFT_mod .* link.length ./ link.FFT;
N_jam = 4 * link.capacity .* link.FFT_mod;
tnk = round(link.FFT_mod / dt);                 % steps a vehicle needs to the end of the link
tnw = round(3 * link.FFT_mod / dt);             % steps a gap needs back to its start

nL = link.count;
nU = nL + source.count;                         % links, then origins
capacity = [link.capacity; inf(source.count,1)];
lagUp = [tnk; zeros(source.count,1)];
tol = 1e-9;                                     % [veh] numerically zero

% vehicles counted up to the START of each step (column tn+1: up to the end of step tn)
Nup = zeros(nU + sink.count, nt+1);             % entered
Ndn = zeros(nU, nt+1);                          % left
Npl = zeros(N.numTotalPathLinks, nt+1);         % entered, for every path on every link of the path
Nmv = zeros(N.numMovements, nt+1);              % entered, for every exit the vehicles will take
first = ones(nU,1);                             % step in which the first vehicle in line entered

%% Departure rates
Npl(N.pathSourceLinkIdx, 2:end) = cumsum(pathDepartures * dt, 2);
isOrigin = N.movementFrom > nL;
Nmv(isOrigin,:) = N.pathLinkToMovement(isOrigin,:) * Npl;
Nup(source.index,:) = N.movementToUnit(source.index,:) * Nmv;

%% COMPUTATION
if verbose, fprintf('Simulating traffic flows'), end
if progress
    dispstat('', 'init')
    dispstat(sprintf('\t0%% Complete'))
end
rows = (1:nL)';
movements = N.movements; movementTo = N.movementTo; eta = N.eta; pathLinks = N.pathLinks; nextRows = N.nextRows;
for tn = 1:nt

    %% Link model
    % vehicles that can be at the end of their link by the end of this step
    ready = zeros(nU,1);
    s = tn + 1 - lagUp;
    k = find(s >= 1);
    ready(k) = Nup(k + (s(k)-1) * size(Nup,1));

    % vehicles a link can take in during this step: what fits by its end, at most capacity
    left = zeros(nL,1);                         % left early enough for the gap to have reached the entrance
    s = tn + 1 - tnw;
    k = rows(s >= 1);
    left(k) = Ndn(k + (s(k)-1) * nU);
    room = min(link.capacity * dt, max(N_jam - Nup(rows,tn) + left, 0));
    supply = [room / dt; inf(source.count + sink.count, 1)];            % [veh/s]

    %% Junction model
    for a = 1:nU                                % every link and origin at its downstream junction
        x = Ndn(a,tn);                          % vehicles that have left so far
        m = movements{a};                       % exits used by the paths on a
        if ready(a) > x && ~isempty(m)
            green = eta(a) * dt;                % its share of the step
            c = first(a);
            while x < ready(a)
                while Nup(a,c+1) <= x, c = c + 1; end
                % the next group in line: the vehicles that entered in step c, evenly mixed
                group = Nup(a,c+1) - Nup(a,c);
                toExit = Nmv(m,c+1) - Nmv(m,c);
                toExit(toExit <= tol) = 0;
                % junction rule of the original (line 165), for this group
                rate = min([capacity(a); supply(movementTo(m)) ./ (toExit / group)]);
                need = (Nup(a,c+1) - x) / rate;
                if need <= green                % the whole group leaves
                    x = Nup(a,c+1);
                    green = green - need;
                else                            % the step ends while it is leaving
                    x = min(x + green * rate, Nup(a,c+1));
                    break
                end
            end
        end
        Ndn(a,tn+1) = x;

        % the vehicles up to the new count have left, each on its own path
        r = pathLinks{a};
        q = nextRows{a};                        % the same vehicles on the next link of their paths
        if x > Ndn(a,tn)
            c = first(a);
            while Nup(a,c+1) < x, c = c + 1; end
            first(a) = c;
            f = (x - Nup(a,c)) / (Nup(a,c+1) - Nup(a,c));
            Npl(q,tn+1) = max(Npl(r,c) + f * (Npl(r,c+1) - Npl(r,c)), Npl(q,tn));
        else
            Npl(q,tn+1) = Npl(q,tn);
        end
    end

    % vehicles that have entered every link and sink by the end of the step
    onLinks = N.pathLinkToMovement * Npl(:,tn+1);
    Nmv(~isOrigin,tn+1) = onLinks(~isOrigin);
    Nup(rows,tn+1) = N.movementToUnit(rows,:) * Nmv(:,tn+1);
    Nup(sink.index,tn+1) = N.pathLinkToSink * Npl(:,tn+1);

    if progress && mod(tn, 40) == 0, dispstat(sprintf('\t%6.0f%% Complete', tn/nt*100)), end
end
if progress, dispstat(sprintf('\t%6.0f%% Complete', 100)), elseif verbose, fprintf('\n'), end

%% Path travel times
if verbose, fprintf('Computing path travel times\n'), end
Npl = []; Nmv = [];                             % not needed any more
tie = 1e-6;                                     % [veh] counts this close are equal
reach = cell(nU,1);                             % count curve of the exit without its flat pieces
for a = 1:nU
    [value, index] = unique(Ndn(a,:), 'first');
    reach{a} = {value(:), index(:) - 1};        % count, step boundary at which it is first reached
end
depart = 0:nt-1;
X = repmat(depart, path.count, 1);              % time of every vehicle, in steps
seen = true(path.count, nt);                    % its position is known from the simulation
units = [path.sourceIndex(:), N.pathList];      % the origin and the links of every path
len = path.linkCount(:) + 1;
nRows = size(Nup,1);
for p = 1:max(len)                              % the p-th unit of every path, all paths at once
    act = find(len >= p);
    [A, o] = sort(units(act,p));
    act = act(o);
    stop = [find(diff(A)); numel(A)];
    start = [1; stop(1:end-1) + 1];
    for g = 1:numel(start)                      % the paths whose p-th unit is a
        r = act(start(g):stop(g));
        a = A(start(g));
        x = X(r,:);
        c = min(floor(x), nt-1);
        v = Nup(a + c*nRows) + (x - c) .* (Nup(a + (c+1)*nRows) - Nup(a + c*nRows));   % its place in line (3.13)
        value = reach{a}{1};
        bin = discretize(v - tie, [-inf; value; inf], 'IncludedEdge', 'right');
        y = zeros(size(x));
        k = bin > 1 & bin <= numel(value);
        hi = bin(k); hi = hi(:);
        vk = v(k); vk = vk(:);
        y(k) = reach{a}{2}(hi) - 1 + min(max((vk - value(hi-1)) ./ (value(hi) - value(hi-1)), 0), 1);
        y(bin > numel(value)) = nt;             % still on the link at the end
        outside = x >= nt;
        seen(r,:) = seen(r,:) & ~outside & bin <= numel(value);
        y(outside) = 0;
        X(r,:) = max(x + lagUp(a), y);
    end
end
delay = (X - depart) * dt;
arrived = seen & X <= nt;

%% OUTPUTS
totalDepartures = sum(Nup(source.index,end));
totalArrivals = sum(Nup(sink.index,end));
if verbose, fprintf('Total departures = %0.1f\nTotal arrivals   = %0.1f\n\n', totalDepartures, totalArrivals), end
if nargout > 1
    link.Nup = Nup(link.index,1:nt);
    link.Ndn = Ndn(link.index,1:nt);
    link.Qin = diff(Nup(link.index,:),1,2) / dt;
    link.Qout = diff(Ndn(link.index,:),1,2) / dt;
    link.density = (link.Nup - link.Ndn) ./ link.length_mod(:, ones(1,nt));
    link.jamDensity = N_jam ./ link.length_mod;
    source.Nup = Nup(source.index,1:nt);
    source.Ndn = Ndn(source.index,1:nt);
    source.Qin = diff(Nup(source.index,:),1,2) / dt;
    source.Qout = diff(Ndn(source.index,:),1,2) / dt;
    sink.Nup = Nup(sink.index,1:nt);
    sink.Qin = diff(Nup(sink.index,:),1,2) / dt;
    out = struct('link', link, 'source', source, 'sink', sink, 'arrived', arrived, ...
        'NupEnd', Nup(:,end), 'NdnEnd', Ndn(:,end), 'totalDepartures', totalDepartures, 'totalArrivals', totalArrivals);
end
end


function N = prepare(S)
% Index tables of the network: a movement is an approach and one of its exits.
N.link = S.link; N.source = S.source; N.sink = S.sink; N.path = S.path;
N.pathList = S.pathList;
N.pathSourceLinkIdx = S.pathSourceLinkIdx;
N.numTotalPathLinks = S.numTotalPathLinks;
nU = S.link.count + S.source.count;
nAll = nU + S.sink.count;
N.eta = zeros(nU,1);
N.movements = cell(nU,1);
N.pathLinks = cell(nU,1);
N.nextPathLink = zeros(S.numTotalPathLinks,1);
from = zeros(0,1); to = zeros(0,1); row = zeros(0,1); col = zeros(0,1);
for i = 1:S.node.count
    Lin = S.linksIn{i};
    Lout = S.linksOut{i};
    for ik = 1:S.numLinksIn(i)
        a = Lin(ik);
        N.eta(a) = S.node.signalPriorities{i}(ik);
        for jk = 1:S.numLinksOut(i)
            in = S.pathLinksIn{i}{ik,jk}(:);
            if isempty(in), continue, end
            from(end+1,1) = a; to(end+1,1) = Lout(jk); %#ok<AGROW>
            row = [row; repmat(numel(from), numel(in), 1)]; col = [col; in]; %#ok<AGROW>
            N.movements{a}(end+1,1) = numel(from);
            N.pathLinks{a} = [N.pathLinks{a}; in];
            N.nextPathLink(in) = S.pathLinksOut{i}{ik,jk}(:);
        end
    end
end
N.nextRows = cell(nU,1);
for a = 1:nU, N.nextRows{a} = N.nextPathLink(N.pathLinks{a}); end
N.numMovements = numel(from);
N.movementFrom = from;
N.movementTo = to;
N.pathLinkToMovement = sparse(row, col, 1, numel(from), S.numTotalPathLinks);
N.movementToUnit = sparse(from, (1:numel(from))', 1, nAll, numel(from));
last = numel(S.pathSourceLinkIdx);              % path links of the sinks are the last ones
sinkRows = (S.numTotalPathLinks - last + 1 : S.numTotalPathLinks)';
N.pathLinkToSink = sparse(S.path.sinkIndex(:) - nU, sinkRows, 1, S.sink.count, S.numTotalPathLinks);
end
