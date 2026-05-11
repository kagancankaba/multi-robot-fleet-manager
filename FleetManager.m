classdef FleetManager < matlab.apps.AppBase

    properties (Access = public)
        UIFigure matlab.ui.Figure
        GridLayout matlab.ui.container.GridLayout

        LeftPanel matlab.ui.container.Panel
        RandomMapButton matlab.ui.control.Button
        NarrowCorridorButton matlab.ui.control.Button
        PlaceRobotsButton matlab.ui.control.Button

        PlannerDropDown matlab.ui.control.DropDown
        CollisionDropDown matlab.ui.control.DropDown

        StartButton matlab.ui.control.Button
        StopButton matlab.ui.control.Button
        ResetButton matlab.ui.control.Button
        PlotVelocitiesButton matlab.ui.control.Button

        ShowPlannedCheckBox matlab.ui.control.CheckBox
        ShowActualCheckBox matlab.ui.control.CheckBox
        ShowWaitForCheckBox matlab.ui.control.CheckBox

        TimeLabel matlab.ui.control.Label
        DeadlockLabel matlab.ui.control.Label
        CompletedLabel matlab.ui.control.Label
        SeedLabel matlab.ui.control.Label

        RightPanel matlab.ui.container.Panel
        MapAxes matlab.ui.control.UIAxes
        WfgAxes matlab.ui.control.UIAxes
        VWAxes matlab.ui.control.UIAxes
        WheelsAxes matlab.ui.control.UIAxes

        SimTimer timer
    end

    properties (Access = private)
        MapSize (1,1) double = 50
        NumRobots (1,1) double = 10
        dt (1,1) double = 0.2

        seed (1,1) double = 0
        gridOcc logical
        occMap binaryOccupancyMap

        robots struct
        plannedPaths cell
        execPaths cell
        completed logical
        stepIdx (1,1) double = 0
        simTime (1,1) double = 0

        wfg double
        deadlockFlag logical = false

    end

    methods (Access = public)
        function app = FleetManager()
            createComponents(app);
            registerApp(app, app.UIFigure);
            runStartupFcn(app, @startupFcn);
            if nargout == 0, clear app; end
        end

        function delete(app)
            if ~isempty(app.SimTimer) && isvalid(app.SimTimer)
                try
                    stop(app.SimTimer);
                catch
                end
                delete(app.SimTimer);
            end
            if ~isempty(app.UIFigure) && isvalid(app.UIFigure)
                delete(app.UIFigure);
            end
        end
    end

    methods (Access = private)
        function startupFcn(app)
            app.SimTimer = timer( ...
                'ExecutionMode','fixedRate', ...
                'Period', app.dt, ...
                'TimerFcn', @(~,~)onTimer(app));

            app.completed = false(1, app.NumRobots);
            app.generateRandomMap();
            app.updateMetricsUI();
            app.plotAll();
        end
    end

    methods (Access = private)
        function RandomMapButtonPushed(app, ~)
            app.stopSim();
            app.generateRandomMap();
            app.resetRobotsOnly();
            app.plotAll();
        end

        function NarrowCorridorButtonPushed(app, ~)
            app.stopSim();
            app.generateNarrowCorridor();
            app.resetRobotsOnly();
            app.plotAll();
        end

        function PlaceRobotsButtonPushed(app, ~)
            app.stopSim();
            app.placeRobotsAndPlan();
            app.plotAll();
        end

        function StartButtonPushed(app, ~)
            if isempty(app.robots)
                uialert(app.UIFigure,'Önce Robotları Yerleştir.','Uyarı'); return;
            end
            start(app.SimTimer);
            app.StartButton.Enable = 'off';
            app.StopButton.Enable = 'on';
        end

        function StopButtonPushed(app, ~)
            app.stopSim();
        end

        function ResetButtonPushed(app, ~)
            app.stopSim();
            app.simTime = 0;
            app.stepIdx = 0;
            if ~isempty(app.robots)
                for i=1:app.NumRobots
                    app.robots(i).posRC = app.robots(i).startRC;
                    app.robots(i).pathIdx = 1;
                    app.robots(i).waitCount = 0;
                    app.robots(i).theta = 0;
                    app.robots(i).t=[]; app.robots(i).v=[]; app.robots(i).w=[];
                    app.robots(i).wl=[]; app.robots(i).wr=[];
                    app.execPaths{i} = app.robots(i).startRC;
                end
                plannerName = app.PlannerDropDown.Value;
                for i = 1:app.NumRobots
                    app.plannedPaths{i} = fm_plan(app.gridOcc, app.robots(i).startRC, app.robots(i).goalRC, plannerName);
                    app.robots(i).pathIdx = 1;
                
                    if ~isempty(app.plannedPaths{i}) && ~isequal(app.plannedPaths{i}(1,:), app.robots(i).startRC)
                        app.plannedPaths{i} = [app.robots(i).startRC; app.plannedPaths{i}];
                    end
                end
                app.completed = false(1,app.NumRobots);
            end
            app.deadlockFlag = false;
            app.wfg = zeros(app.NumRobots);
            app.updateMetricsUI();
            app.plotAll();
        end

        function PlotVelocitiesButtonPushed(app, ~)
            if isempty(app.robots)
                uialert(app.UIFigure,'Önce simülasyon/robotlar olmalı.','Uyarı'); return;
            end
            app.plotSpeedPanels();
        end

        function onTimer(app)
            if isempty(app.robots)
                app.stopSim(); return;
            end
            if all(app.completed)
                app.stopSim(); return;
            end

            [app.robots, app.execPaths, app.completed, app.wfg, app.deadlockFlag, app.plannedPaths] = ...
                fm_sim_step(app.gridOcc, app.robots, app.plannedPaths, app.execPaths, app.dt, ...
                        app.CollisionDropDown.Value, app.PlannerDropDown.Value);


            app.simTime = app.simTime + app.dt;
            app.stepIdx = app.stepIdx + 1;

            app.updateMetricsUI();
            app.plotAll();
        end

        function stopSim(app)
            if ~isempty(app.SimTimer) && isvalid(app.SimTimer)
                try
                    stop(app.SimTimer);
                catch
                end
            end
            app.StartButton.Enable = 'on';
            app.StopButton.Enable = 'off';
        end
    end

    methods (Access = private)
        function generateRandomMap(app)
            app.seed = randi(1e9);
            rng(app.seed);

            N = app.MapSize;
            grid = false(N,N);

            target = 0.15 + rand()*0.15;
            tol = 0.02;

            types = {'rect','lu','walls','ellipse'};
            probs = [0.35 0.25 0.25 0.15]; probs = probs/sum(probs);

            iter=0; maxIter=400;
            while mean(grid(:)) < (target-tol) && iter < maxIter
                iter=iter+1;
                t = types{find(rand<=cumsum(probs),1,'first')};
                switch t
                    case 'rect',    grid = addRect(grid);
                    case 'lu',      grid = addLU(grid);
                    case 'walls',   grid = addWalls(grid);
                    case 'ellipse', grid = addEllipse(grid);
                end
            end

            grid = enforceSingleComponent(grid);
            grid = pruneDeadends(grid, 2, 0.15);
            grid = enforceSingleComponent(grid);

            app.gridOcc = grid;
            app.occMap = binaryOccupancyMap(N,N,1);
            [r,c]=find(grid);
            if ~isempty(r)
                setOccupancy(app.occMap, [r c], 1);
            end

            app.SeedLabel.Text = sprintf('Seed: %d', app.seed);
        end

        function generateNarrowCorridor(app)
            app.seed = randi(1e9);
            rng(app.seed);

            app.occMap = binaryOccupancyMap(app.MapSize, app.MapSize, 1);

            setOccupancy(app.occMap, [3 28], ones(22, 7), 'local');
            setOccupancy(app.occMap, [12 28], ones(22, 7), 'local');
            setOccupancy(app.occMap, [21 28], ones(22, 7), 'local');
            setOccupancy(app.occMap, [30 28], ones(22, 7), 'local');
            setOccupancy(app.occMap, [39 28], ones(22, 7), 'local');
            setOccupancy(app.occMap, [3 0], ones(22, 7), 'local');
            setOccupancy(app.occMap, [12 0], ones(22, 7), 'local');
            setOccupancy(app.occMap, [21 0], ones(22, 7), 'local');
            setOccupancy(app.occMap, [30 0], ones(22, 7), 'local');
            setOccupancy(app.occMap, [39 0], ones(22, 7), 'local');
            setOccupancy(app.occMap, [23 24], ones(2, 4), 'local');
            occGrid = getOccupancy(app.occMap);
            app.gridOcc = occGrid > 0.5;

            app.SeedLabel.Text = sprintf('Seed: %d', app.seed);
        end
    end

    methods (Access = private)
        function resetRobotsOnly(app)
            app.robots = [];
            app.plannedPaths = {};
            app.execPaths = {};
            app.completed = false(1, app.NumRobots);
            app.simTime = 0;
            app.stepIdx = 0;
            app.deadlockFlag = false;
            app.wfg = zeros(app.NumRobots);
        end

        function placeRobotsAndPlan(app)
            N = app.MapSize;
            freeMask = ~app.gridOcc;

            app.robots = repmat(struct(), 1, app.NumRobots);
            app.plannedPaths = cell(1, app.NumRobots);
            app.execPaths = cell(1, app.NumRobots);
            app.completed = false(1, app.NumRobots);

            used = false(N,N);

            for i=1:app.NumRobots
                s = sampleFree(freeMask, used);
                used(s(1),s(2))=true;

                cls = mod(i-1,3)+1;
                g = pickGoalByShortestPath(freeMask, s, cls, used);
                used(g(1),g(2))=true;

                app.robots(i).id = i;
                app.robots(i).startRC = s;
                app.robots(i).goalRC = g;
                app.robots(i).posRC = s;
                app.robots(i).pathIdx = 1;
                app.robots(i).waitCount = 0;
                app.robots(i).theta = 0;

                app.robots(i).t=[]; app.robots(i).v=[]; app.robots(i).w=[];
                app.robots(i).wl=[]; app.robots(i).wr=[];
            end

            plannerName = app.PlannerDropDown.Value;
            for i=1:app.NumRobots
                p = fm_plan(app.gridOcc, app.robots(i).startRC, app.robots(i).goalRC, plannerName);
                app.plannedPaths{i} = p;
                app.execPaths{i} = app.robots(i).startRC;
                app.robots(i).pathIdx = 1;
            end

            app.simTime = 0; app.stepIdx = 0;
            app.deadlockFlag=false; app.wfg=zeros(app.NumRobots);
        end
    end

    methods (Access = private)
        function updateMetricsUI(app)
            app.TimeLabel.Text = sprintf('Süre: %.1f s', app.simTime);
            app.CompletedLabel.Text = sprintf('Tamamlanan: %d/%d', nnz(app.completed), app.NumRobots);
            app.DeadlockLabel.Text = sprintf('Deadlock: %s', string(app.deadlockFlag));
        end

        function plotAll(app)
            app.plotMapPanel();
            app.plotWFGPanel();
        end

        function plotMapPanel(app)
            ax = app.MapAxes;
            cla(ax); hold(ax,'on');

            imagesc(ax, ~app.gridOcc);
            axis(ax,'equal'); axis(ax,'tight');
            set(ax,'YDir','normal');
            title(ax,'Harita');

            if isempty(app.robots)
                hold(ax,'off'); return;
            end

            cols = lines(app.NumRobots);

            if app.ShowPlannedCheckBox.Value
                for i=1:app.NumRobots
                    p = app.plannedPaths{i};
                    if ~isempty(p) && size(p,1)>1
                        plot(ax, p(:,2), p(:,1), '--', 'Color', cols(i,:), 'LineWidth', 1.2);
                    end
                end
            end

            if app.ShowActualCheckBox.Value
                for i=1:app.NumRobots
                    e = app.execPaths{i};
                    if ~isempty(e) && size(e,1)>1
                        plot(ax, e(:,2), e(:,1), '-', 'Color', cols(i,:), 'LineWidth', 1.6);
                    end
                end
            end

            for i=1:app.NumRobots
                plot(ax, app.robots(i).goalRC(2), app.robots(i).goalRC(1), 'x', ...
                    'Color', cols(i,:), 'LineWidth', 2, 'MarkerSize', 8);
                plot(ax, app.robots(i).posRC(2), app.robots(i).posRC(1), 'o', ...
                    'Color', cols(i,:), 'MarkerFaceColor', cols(i,:), 'MarkerSize', 6);
            end

            hold(ax,'off');
        end

        function plotWFGPanel(app)
            ax = app.WfgAxes;
            cla(ax);
            if ~app.ShowWaitForCheckBox.Value || isempty(app.wfg)
                title(ax,'Wait-For Graph (kapalı)');
                return;
            end
            G = digraph(app.wfg);
            plot(ax, G, 'Layout','circle', 'ArrowSize', 10);
            title(ax,'Wait-For Graph');
        end

        function plotSpeedPanels(app)
            ax1 = app.VWAxes; cla(ax1); hold(ax1,'on');
            ax2 = app.WheelsAxes; cla(ax2); hold(ax2,'on');

            cols = lines(app.NumRobots);
            for i=1:app.NumRobots
                r = app.robots(i);
                if isempty(r.t), continue; end
                plot(ax1, r.t, r.v, '-', 'Color', cols(i,:), 'LineWidth', 1.2);
                plot(ax1, r.t, r.w, '--','Color', cols(i,:), 'LineWidth', 1.2);
                plot(ax2, r.t, r.wl, '-', 'Color', cols(i,:), 'LineWidth', 1.2);
                plot(ax2, r.t, r.wr, '--','Color', cols(i,:), 'LineWidth', 1.2);
            end
            grid(ax1,'on'); grid(ax2,'on');
            xlabel(ax1,'t (s)'); ylabel(ax1,'v (m/s), w (rad/s)'); title(ax1,'v(t) & w(t)');
            xlabel(ax2,'t (s)'); ylabel(ax2,'\omega (rad/s)'); title(ax2,'Wheel speeds');
            hold(ax1,'off'); hold(ax2,'off');
        end
    end

    methods (Access = private)
        function createComponents(app)
            app.UIFigure = uifigure('Visible','off');
            app.UIFigure.Position = [100 100 1400 760];
            app.UIFigure.Name = 'Fleet Manager (MATLAB App)';

            app.GridLayout = uigridlayout(app.UIFigure);
            app.GridLayout.ColumnWidth = {260,'1x'};
            app.GridLayout.RowHeight = {'1x'};

            app.LeftPanel = uipanel(app.GridLayout);
            app.LeftPanel.Title = 'Kontroller';
            app.LeftPanel.Layout.Row = 1;
            app.LeftPanel.Layout.Column = 1;

            app.RightPanel = uipanel(app.GridLayout);
            app.RightPanel.Title = 'Görselleştirme';
            app.RightPanel.Layout.Row = 1;
            app.RightPanel.Layout.Column = 2;

            y = 690;

            app.SeedLabel = uilabel(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Seed: -','FontWeight','bold'); y=y-30;

            app.TimeLabel = uilabel(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Süre: 0.0 s'); y=y-25;

            app.DeadlockLabel = uilabel(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Deadlock: false'); y=y-25;

            app.CompletedLabel = uilabel(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Tamamlanan: 0/10'); y=y-35;

            app.RandomMapButton = uibutton(app.LeftPanel,'push', ...
                'Position',[10 y 240 26], 'Text','Random Map', ...
                'ButtonPushedFcn', @(~,~)RandomMapButtonPushed(app)); y=y-32;

            app.NarrowCorridorButton = uibutton(app.LeftPanel,'push', ...
                'Position',[10 y 240 26], 'Text','Dar Koridor', ...
                'ButtonPushedFcn', @(~,~)NarrowCorridorButtonPushed(app)); y=y-32;

            app.PlaceRobotsButton = uibutton(app.LeftPanel,'push', ...
                'Position',[10 y 240 26], 'Text','Robotları Yerleştir', ...
                'ButtonPushedFcn', @(~,~)PlaceRobotsButtonPushed(app)); y=y-45;

            uilabel(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Planlayıcı','FontWeight','bold'); y=y-24;

            app.PlannerDropDown = uidropdown(app.LeftPanel, ...
                'Position',[10 y 240 24], ...
                'Items', {'A* Grid','Dijkstra','PRM'}, ...
                'Value','A* Grid'); y=y-40;

            uilabel(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Çakışma Yönetimi','FontWeight','bold'); y=y-24;

            app.CollisionDropDown = uidropdown(app.LeftPanel, ...
                'Position',[10 y 240 24], ...
                'Items', {'Wait (Priority)','Replan (Local)','Hybrid (Wait+Replan)'}, ...
                'Value','Hybrid (Wait+Replan)'); y=y-45;

            app.StartButton = uibutton(app.LeftPanel,'push', ...
                'Position',[10 y 115 28], 'Text','Başlat', ...
                'ButtonPushedFcn', @(~,~)StartButtonPushed(app));
            app.StopButton = uibutton(app.LeftPanel,'push', ...
                'Position',[135 y 115 28], 'Text','Durdur', 'Enable','off', ...
                'ButtonPushedFcn', @(~,~)StopButtonPushed(app)); y=y-35;

            app.ResetButton = uibutton(app.LeftPanel,'push', ...
                'Position',[10 y 240 26], 'Text','Sıfırla', ...
                'ButtonPushedFcn', @(~,~)ResetButtonPushed(app)); y=y-35;

            app.PlotVelocitiesButton = uibutton(app.LeftPanel,'push', ...
                'Position',[10 y 240 26], 'Text','Hız Grafiklerini Göster', ...
                'ButtonPushedFcn', @(~,~)PlotVelocitiesButtonPushed(app)); y=y-45;

            uilabel(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Katmanlar','FontWeight','bold'); y=y-24;

            app.ShowPlannedCheckBox = uicheckbox(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Planlanan Rota (kesik)','Value',true); y=y-22;
            app.ShowActualCheckBox = uicheckbox(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Gerçekleşen Yol (düz)','Value',true); y=y-22;
            app.ShowWaitForCheckBox = uicheckbox(app.LeftPanel,'Position',[10 y 240 20], ...
                'Text','Wait-For Graph','Value',true); y=y-22;

            gl = uigridlayout(app.RightPanel);
            gl.RowHeight = {'2x','1x'};
            gl.ColumnWidth = {'1x','1x','1x'};
            gl.Padding = [8 8 8 8];
            gl.RowSpacing = 8; gl.ColumnSpacing = 8;

            app.MapAxes = uiaxes(gl); app.MapAxes.Layout.Row=1; app.MapAxes.Layout.Column=[1 3];
            title(app.MapAxes,'Harita'); xlabel(app.MapAxes,'X ekseni'); ylabel(app.MapAxes,'Y ekseni');

            app.WfgAxes = uiaxes(gl); app.WfgAxes.Layout.Row=2; app.WfgAxes.Layout.Column=1;
            title(app.WfgAxes,'Wait-For Graph');

            app.VWAxes = uiaxes(gl); app.VWAxes.Layout.Row=2; app.VWAxes.Layout.Column=2;
            title(app.VWAxes,'v(t), w(t)');

            app.WheelsAxes = uiaxes(gl); app.WheelsAxes.Layout.Row=2; app.WheelsAxes.Layout.Column=3;
            title(app.WheelsAxes,'Tekerlek Hızları');

            app.UIFigure.Visible = 'on';
        end
    end
end

function s = sampleFree(freeMask, usedMask)
    [r,c] = find(freeMask & ~usedMask);
    if isempty(r), error('Boş hücre yok.'); end
    k = randi(numel(r));
    s = [r(k) c(k)];
end

function g = pickGoalByShortestPath(freeMask, startRC, cls, usedMask)
    N = size(freeMask,1);
    diam = hypot(N,N);

    switch cls
        case 1, rr=[0.10 0.20];
        case 2, rr=[0.30 0.50];
        otherwise, rr=[0.60 0.95];
    end
    dmin = rr(1)*diam; dmax = rr(2)*diam;

    D = bfsDistances(freeMask, startRC);
    cand = find(isfinite(D) & D>=dmin & D<=dmax);
    if isempty(cand), cand = find(isfinite(D)); end

    if ~isempty(usedMask)
        cand = cand(~usedMask(cand));
        if isempty(cand), cand = find(isfinite(D) & ~usedMask); end
    end

    idx = cand(randi(numel(cand)));
    [r,c] = ind2sub([N N], idx);
    g = [r c];
end

function D = bfsDistances(freeMask, s)
    N = size(freeMask,1);
    D = inf(N,N);
    sr=s(1); sc=s(2);
    if ~freeMask(sr,sc), return; end
    D(sr,sc)=0;
    q = zeros(N*N,2); head=1; tail=1;
    q(tail,:)=[sr sc];
    dirs=[1 0;-1 0;0 1;0 -1];
    while head<=tail
        r=q(head,1); c=q(head,2); head=head+1;
        for k=1:4
            rn=r+dirs(k,1); cn=c+dirs(k,2);
            if rn>=1&&rn<=N&&cn>=1&&cn<=N&&freeMask(rn,cn)
                if D(rn,cn) > D(r,c)+1
                    D(rn,cn)=D(r,c)+1;
                    tail=tail+1;
                    q(tail,:)=[rn cn];
                end
            end
        end
    end
end

function path = fm_plan(gridOcc, startRC, goalRC, plannerName, dynOcc)
    if nargin < 5 || isempty(dynOcc)
        dynOcc = false(size(gridOcc));
    end

    useGridOnly = any(dynOcc(:));

    freeMask = ~(gridOcc | dynOcc);

    switch plannerName
        case 'A* Grid'
            path = astarGrid(freeMask, startRC, goalRC);

        case 'Dijkstra'
            path = dijkstraGrid(freeMask, startRC, goalRC);

        case 'PRM'
            if useGridOnly
                path = astarGrid(freeMask, startRC, goalRC);
                return;
            end

            try
                if exist('plannerPRM','class') ~= 8 || ...
                   exist('stateSpaceSE2','class') ~= 8 || ...
                   exist('validatorOccupancyMap','class') ~= 8
                    path = astarGrid(freeMask, startRC, goalRC);
                    return;
                end

                N = size(gridOcc,1);
                occMap = binaryOccupancyMap(N,N,1);
                [r,c]=find(gridOcc);
                if ~isempty(r), setOccupancy(occMap,[r c],1); end

                ss = stateSpaceSE2([1 N; 1 N; -pi pi]);
                sv = validatorOccupancyMap(ss);
                sv.Map = occMap;
                sv.ValidationDistance = 0.5;

                prm = plannerPRM(sv);
                prm.NumNodes = 250;
                prm.ConnectionDistance = 12;

                if ismethod(prm, 'findpath')
                    p = findpath(prm, [startRC 0], [goalRC 0]);
                elseif ismethod(prm, 'plan')
                    pth = plan(prm, [startRC 0], [goalRC 0]);
                    if isstruct(pth) && isfield(pth,'States')
                        p = pth.States;
                    elseif isa(pth,'navPath')
                        p = pth.States;
                    else
                        p = [];
                    end
                else
                    p = [];
                end

                if isempty(p)
                    path = [];
                else
                    path = unique(round(p(:,1:2)),'rows','stable');
                end
            catch
                path = astarGrid(freeMask, startRC, goalRC);
            end

        case 'RRT*'
            if useGridOnly
                path = astarGrid(freeMask, startRC, goalRC);
                return;
            end

            try
                if exist('plannerRRTStar','class') ~= 8 || ...
                   exist('stateSpaceSE2','class') ~= 8 || ...
                   exist('validatorOccupancyMap','class') ~= 8
                    path = astarGrid(freeMask, startRC, goalRC);
                    return;
                end

                N = size(gridOcc,1);
                occMap = binaryOccupancyMap(N,N,1);
                [r,c]=find(gridOcc); if ~isempty(r), setOccupancy(occMap,[r c],1); end

                ss = stateSpaceSE2([1 N; 1 N; -pi pi]);
                sv = validatorOccupancyMap(ss); sv.Map = occMap; sv.ValidationDistance=0.5;

                rrt = plannerRRTStar(ss,sv);
                rrt.MaxIterations=1500;
                rrt.MaxConnectionDistance=10;

                pth = plan(rrt,[startRC 0],[goalRC 0]);
                if isempty(pth.States)
                    path = [];
                else
                    path = unique(round(pth.States(:,1:2)),'rows','stable');
                end
            catch
                path = astarGrid(freeMask, startRC, goalRC);
            end

        otherwise
            path = astarGrid(freeMask, startRC, goalRC);
    end

    if ~isempty(path)
        if ~isequal(path(1,:),startRC), path=[startRC; path]; end
        if ~isequal(path(end,:),goalRC), path=[path; goalRC]; end
    end
end


function path = astarGrid(freeMask, s, g)
    N = size(freeMask,1);
    sr=s(1); sc=s(2); gr=g(1); gc=g(2);
    if ~freeMask(sr,sc) || ~freeMask(gr,gc), path=[]; return; end

    G = inf(N,N); F = inf(N,N);
    came = zeros(N,N,2,'int16');
    open = false(N,N); closed=false(N,N);
    G(sr,sc)=0; F(sr,sc)=abs(sr-gr)+abs(sc-gc);
    open(sr,sc)=true;
    dirs=[1 0;-1 0;0 1;0 -1];

    while any(open(:))
        idxs=find(open);
        [~,k]=min(F(idxs));
        cur=idxs(k);
        [r,c]=ind2sub([N N],cur);

        if r==gr && c==gc
            path=[gr gc];
            while ~(r==sr && c==sc)
                pr=came(r,c,1); pc=came(r,c,2);
                r=pr; c=pc;
                path=[r c; path];
            end
            return;
        end

        open(r,c)=false; closed(r,c)=true;
        for i=1:4
            rn=r+dirs(i,1); cn=c+dirs(i,2);
            if rn<1||rn>N||cn<1||cn>N, continue; end
            if ~freeMask(rn,cn) || closed(rn,cn), continue; end
            tentative = G(r,c)+1;
            if ~open(rn,cn), open(rn,cn)=true; end
            if tentative < G(rn,cn)
                came(rn,cn,1)=r; came(rn,cn,2)=c;
                G(rn,cn)=tentative;
                F(rn,cn)=tentative + abs(rn-gr)+abs(cn-gc);
            end
        end
    end
    path=[];
end

function path = dijkstraGrid(freeMask, s, g)
    N = size(freeMask,1);
    sr=s(1); sc=s(2); gr=g(1); gc=g(2);
    if ~freeMask(sr,sc) || ~freeMask(gr,gc), path=[]; return; end

    dist = inf(N,N);
    dist(sr,sc)=0;
    prev = zeros(N,N,2,'int16');
    visited = false(N,N);

    Q = [0 sr sc];

    dirs = [1 0; -1 0; 0 1; 0 -1];

    while ~isempty(Q)
        [~,k]=min(Q(:,1));
        cur = Q(k,:); Q(k,:)=[];
        d=cur(1); r=cur(2); c=cur(3);

        if visited(r,c), continue; end
        visited(r,c)=true;

        if r==gr && c==gc, break; end

        for i=1:4
            rn=r+dirs(i,1); cn=c+dirs(i,2);
            if rn<1||rn>N||cn<1||cn>N, continue; end
            if ~freeMask(rn,cn) || visited(rn,cn), continue; end

            nd = d + 1;
            if nd < dist(rn,cn)
                dist(rn,cn)=nd;
                prev(rn,cn,1)=r; prev(rn,cn,2)=c;
                Q(end+1,:)=[nd rn cn];
            end
        end
    end

    if isinf(dist(gr,gc)), path=[]; return; end

    path = [gr gc];
    r=gr; c=gc;
    while ~(r==sr && c==sc)
        pr = prev(r,c,1); pc = prev(r,c,2);
        if pr==0 && pc==0, break; end
        r=pr; c=pc;
        path=[r c; path];
    end
end

function [robots, execPaths, completed, wfg, deadlockNow, plannedPaths] = ...
    fm_sim_step(gridOcc, robots, plannedPaths, execPaths, dt, collisionStrategy, plannerName)

    N = numel(robots);
    completed = false(1,N);

    for i=1:N
        completed(i) = isequal(robots(i).posRC, robots(i).goalRC);
    end

    nextRC = zeros(N,2);
    wantMove = true(1,N);

    for i=1:N
        if completed(i)
            nextRC(i,:) = robots(i).posRC;
            wantMove(i)=false;
            continue;
        end
        p = plannedPaths{i};
        if isempty(p) || robots(i).pathIdx >= size(p,1)
            nextRC(i,:) = robots(i).posRC;
            wantMove(i)=false;
            continue;
        end
        nextRC(i,:) = p(robots(i).pathIdx+1,:);
    end

    wfg = zeros(N,N);
    blocked = false(1,N);

    for i=1:N
        if wantMove(i)
            r=nextRC(i,1); c=nextRC(i,2);
            if r<1||r>size(gridOcc,1)||c<1||c>size(gridOcc,2) || gridOcc(r,c)
                blocked(i)=true;
            end
        end
    end

    for i=1:N
        for j=i+1:N
            if wantMove(i)&&wantMove(j) && isequal(nextRC(i,:), nextRC(j,:))
                if robots(i).id < robots(j).id
                    blocked(j)=true; wfg(j,i)=1;
                else
                    blocked(i)=true; wfg(i,j)=1;
                end
            end
        end
    end

    for i=1:N
        for j=i+1:N
            if wantMove(i)&&wantMove(j)
                if isequal(nextRC(i,:), robots(j).posRC) && isequal(nextRC(j,:), robots(i).posRC)
                    blocked(i)=true; blocked(j)=true;
                    wfg(i,j)=1; wfg(j,i)=1;
                end
            end
        end
    end

    deadlockNow = hasCycle(wfg);

    doReplan = contains(collisionStrategy, 'Replan', 'IgnoreCase', true);
    doWait   = contains(collisionStrategy, 'Wait',   'IgnoreCase', true);

    isHybrid = contains(collisionStrategy, 'Hybrid', 'IgnoreCase', true);

    dyn = false(size(gridOcc));
    for k=1:N
        pr = robots(k).posRC(1); pc = robots(k).posRC(2);
        if pr>=1 && pr<=size(dyn,1) && pc>=1 && pc<=size(dyn,2)
            dyn(pr,pc)=true;
        end
    end

    if doReplan || isHybrid
        for i=1:N
            if completed(i), continue; end
            if ~blocked(i), continue; end

            robots(i).waitCount = robots(i).waitCount + 1;

            if isHybrid && robots(i).waitCount < 5
                continue;
            end

            dyn2 = dyn;
            dyn2(robots(i).posRC(1), robots(i).posRC(2)) = false;

            newPath = fm_plan(gridOcc, robots(i).posRC, robots(i).goalRC, plannerName, dyn2);
            if ~isempty(newPath) && size(newPath,1) > 1
                plannedPaths{i} = newPath;
                robots(i).pathIdx = 1;
                robots(i).waitCount = 0;
                blocked(i) = false;
            end
        end
    end

    if doWait && ~doReplan && ~isHybrid
    end

    for i=1:N
        if completed(i), continue; end
        prev = robots(i).posRC;

        if ~blocked(i) && wantMove(i)
            robots(i).posRC = nextRC(i,:);
            robots(i).pathIdx = robots(i).pathIdx + 1;
            execPaths{i} = [execPaths{i}; robots(i).posRC];
            robots(i) = kinStep(robots(i), prev, robots(i).posRC, dt);
        else
            robots(i).waitCount = robots(i).waitCount + 1;
            robots(i) = kinStep(robots(i), prev, prev, dt);
        end
    end

    for i=1:N
        completed(i) = isequal(robots(i).posRC, robots(i).goalRC);
    end
end


function tf = hasCycle(A)
    N=size(A,1);
    vis=false(1,N); st=false(1,N);
    tf=false;
    for s=1:N
        if ~vis(s)
            if dfs(s), tf=true; return; end
        end
    end
    function out = dfs(u)
        vis(u)=true; st(u)=true;
        nbr=find(A(u,:));
        out=false;
        for v=nbr
            if ~vis(v)
                if dfs(v), out=true; break; end
            elseif st(v)
                out=true; break;
            end
        end
        st(u)=false;
    end
end

function r = kinStep(r, prevRC, newRC, dt)
    cellSize = 1.0;
    L = 0.35; wheelR = 0.08;

    dp = newRC - prevRC;
    dx = dp(2)*cellSize;
    dy = -dp(1)*cellSize;
    dist = hypot(dx,dy);
    v = dist/dt;

    if dist < 1e-9
        w = 0;
    else
        thNew = atan2(dy,dx);
        dth = atan2(sin(thNew-r.theta), cos(thNew-r.theta));
        w = dth/dt;
        r.theta = thNew;
    end

    vl = v - w*L/2;
    vr = v + w*L/2;
    wl = vl/wheelR;
    wr = vr/wheelR;

    if isempty(r.t), tNow=0; else, tNow=r.t(end)+dt; end
    r.t=[r.t; tNow]; r.v=[r.v; v]; r.w=[r.w; w];
    r.wl=[r.wl; wl]; r.wr=[r.wr; wr];
end

function G = addRect(G)
    N=size(G,1);
    sz = sampleSmallBiased([3 3],[14 14]);
    h=sz(1); w=sz(2);
    r0=randi([2,N-h-1]); c0=randi([2,N-w-1]);
    G(r0:r0+h-1, c0:c0+w-1)=true;
end

function G = addLU(G)
    N=size(G,1);
    sz = sampleSmallBiased([5 5],[16 16]);
    h=sz(1); w=sz(2);
    r0=randi([2,N-h-1]); c0=randi([2,N-w-1]);
    arm = randi([2, max(2,floor(min(h,w)/3))]);
    if rand<0.5
        G(r0:r0+h-1, c0:c0+arm-1)=true;
        G(r0+h-arm:r0+h-1, c0:c0+w-1)=true;
    else
        G(r0:r0+h-1, c0:c0+arm-1)=true;
        G(r0:r0+h-1, c0+w-arm:c0+w-1)=true;
        G(r0:r0+arm-1, c0:c0+w-1)=true;
    end
end

function G = addWalls(G)
    N=size(G,1);
    len=randi([round(0.5*N), round(0.9*N)]);
    sep=randi([2 4]); gap=randi([1 2]);
    r0=randi([2, N-len-1]); c0=randi([2, N-sep-2]);
    G(r0:r0+len-1, c0)=true;
    G(r0:r0+len-1, c0+sep)=true;
    gate=randi([r0+2, r0+len-3]);
    G(gate:gate+gap-1, c0)=false;
    G(gate:gate+gap-1, c0+sep)=false;
end

function G = addEllipse(G)
    N=size(G,1);
    rad = sampleSmallBiased([2 2],[8 8]);
    ry=rad(1); rx=rad(2);
    cy=randi([1+ry,N-ry]); cx=randi([1+rx,N-rx]);
    [yy,xx]=ndgrid(1:N,1:N);
    mask=((yy-cy).^2/(ry^2) + (xx-cx).^2/(rx^2)) <= 1;
    G(mask)=true;
end

function v = sampleSmallBiased(vmin, vmax)
    u=rand(1,2).^2;
    v=round(vmin + u.*(vmax-vmin));
    v=max(v,vmin); v=min(v,vmax);
end

function G = enforceSingleComponent(G)
    free = ~G;
    cc = bwconncomp(free,4);
    if cc.NumObjects<=1, return; end
    sz = cellfun(@numel, cc.PixelIdxList);
    [~,ix]=max(sz);
    keep=false(size(free)); keep(cc.PixelIdxList{ix})=true;
    free(~keep)=false;
    G=~free;
end

function G = pruneDeadends(G, L, keepProb)
    free=~G;
    N=size(free,1);
    for it=1:L
        deg=zeros(N,N);
        deg(2:end,:)   = deg(2:end,:)   + free(1:end-1,:);
        deg(1:end-1,:) = deg(1:end-1,:) + free(2:end,:);
        deg(:,2:end)   = deg(:,2:end)   + free(:,1:end-1);
        deg(:,1:end-1) = deg(:,1:end-1) + free(:,2:end);

        dead = free & (deg==1);
        dead = dead & ~(rand(N,N)<keepProb);
        free(dead)=false;
    end
    G=~free;
end
