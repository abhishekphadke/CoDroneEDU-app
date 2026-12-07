function CoDroneApp()
%CODRONEAPP  Full-featured CoDrone EDU flight control GUI.
%
%   CoDroneApp()
%
%   Features:
%     - Keyboard flight control (WASD + Q/E + Z/X) with smooth ramping
%     - Gamepad/joystick support (auto-detected via vrjoystick)
%     - Real-time attitude indicator (artificial horizon)
%     - Live altitude, battery, and sensor readouts
%     - Scrolling altitude plot
%     - Drone LED colour control
%     - Data logging with CSV/MAT export
%     - Speed presets and trim display
%
%   Keyboard Map:
%     W / S  or  Up / Down    :  Pitch (forward / backward)
%     A / D  or  Left / Right :  Roll  (left / right)
%     Q / E                   :  Yaw   (rotate left / rotate right)
%     Z / X                   :  Throttle (down / up)
%     Space                   :  Takeoff / Land toggle
%     Escape                  :  Emergency stop
%     1 / 2 / 3               :  Speed preset (slow / medium / fast)
%
%   Gamepad (if detected):
%     Left stick X/Y   :  Roll / Pitch
%     Right stick X/Y  :  Yaw / Throttle
%     Button 1 (A)     :  Takeoff
%     Button 2 (B)     :  Land
%     Button 3 (X)     :  Emergency stop

%% ====================================================================
%  ONE WINDOW AT A TIME
%  A second copy opens exactly on top of the first, and if the first is
%  still connected it keeps the COM port busy. Reuse it instead.
%  ====================================================================
    existing = findall(groot, 'Type','figure', 'Tag','CoDroneApp');
    if ~isempty(existing)
        try figure(existing(1)); catch; end
        fprintf('CoDroneApp is already open. Using that window.\n');
        return
    end
    % Timers can outlive their window (e.g. after "close all force").
    % Deleting them releases the serial port their callbacks were holding.
    stale = timerfindall('Tag','CoDroneApp');
    if ~isempty(stale); stop(stale); delete(stale); end

%% ====================================================================
%  APP STATE
%  ====================================================================
    app = struct();
    app.drone   = [];                    % CoDroneEDU object
    app.portNames = {};                  % raw port names behind the dropdown
    app.portFree  = false(1,0);          % which of those are not in use
    app.joy     = [];                    % joystick object (or [])
    app.joyName = 'None';
    app.connected = false;
    app.flying    = false;

    % Control values (-100..100)
    app.roll     = 0;
    app.pitch    = 0;
    app.yaw      = 0;
    app.throttle = 0;
    app.speedLevel = 2;

    % Keyboard state: which keys are held
    app.keys = containers.Map('KeyType','char','ValueType','logical');

    % Sensor data
    app.battery     = 0;
    app.attRoll     = 0;
    app.attPitch    = 0;
    app.attYaw      = 0;
    app.height      = 0;
    app.rangeFront  = 0;
    app.flightMode  = 'Unknown';

    % Logging
    app.logging   = false;
    app.logData   = [];   % struct array
    app.logCount  = 0;
    app.logT0     = 0;

    % Plot history
    app.histLen   = 200;   % samples
    app.histAlt   = zeros(1, 200);
    app.histBat   = zeros(1, 200);
    app.histTime  = zeros(1, 200);
    app.histIdx   = 0;

    % Timers
    app.ctrlTimer   = [];   % 20 Hz control loop
    app.sensorTimer = [];   % 5 Hz sensor poll

%% ====================================================================
%  GAMEPAD — disabled by default (keyboard controls work out of the box)
%  To enable gamepad, uncomment the line below that matches your MATLAB:
%     app.joy = sim3d.io.Joystick(1);   % R2023a+
%     app.joy = vrjoystick(1);          % older MATLAB with Simulink 3D
%  ====================================================================
    app.joy = [];
    app.joyName = 'None (keyboard only)';

%% ====================================================================
%  CREATE FIGURE
%  ====================================================================
    figW = 1100; figH = 680;
    screenSz = get(0, 'ScreenSize');
    figX = max(1, round((screenSz(3)-figW)/2));
    figY = max(1, round((screenSz(4)-figH)/2));

    app.fig = figure('Name','CoDrone EDU Flight Controller', ...
        'Tag','CoDroneApp', ...
        'NumberTitle','off', 'MenuBar','none', 'ToolBar','none', ...
        'Position',[figX figY figW figH], 'Resize','off', ...
        'Color',[0.15 0.15 0.18], ...
        'Pointer','arrow', ...
        'HandleVisibility','callback', ...
        'WindowButtonMotionFcn', '', ...
        'WindowKeyPressFcn',   @(~,e) onKeyPress(e), ...
        'WindowKeyReleaseFcn', @(~,e) onKeyRelease(e), ...
        'CloseRequestFcn', @(~,~) onClose());

%% ====================================================================
%  CONNECTION PANEL  (top-left)
%  ====================================================================
    panelConn = uipanel(app.fig, 'Title','Connection', ...
        'Units','pixels', 'Position',[10 590 280 80], ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor','w', ...
        'HighlightColor',[0.4 0.4 0.5], 'FontSize',10);

    % Port dropdown (full width so "COM5  CoDrone controller" fits)
    app.portMenu = uicontrol(panelConn, 'Style','popupmenu', ...
        'String', {'(scanning...)'}, 'Position',[8 32 238 24], 'FontSize',9);

    uicontrol(panelConn, 'Style','pushbutton', ...
        'String',char(8635), 'Position',[250 32 24 24], ...
        'FontSize',12, 'FontWeight','bold', ...
        'ToolTipString','Refresh serial ports', ...
        'Callback', @(~,~) refreshPorts());

    app.btnConnect = uicontrol(panelConn, 'Style','pushbutton', ...
        'String','Connect', 'Position',[8 4 130 24], ...
        'BackgroundColor',[0.2 0.7 0.3], 'ForegroundColor','w', ...
        'FontSize',9, 'FontWeight','bold', 'Callback', @(~,~) onConnect());

    app.btnDisconnect = uicontrol(panelConn, 'Style','pushbutton', ...
        'String','Disconnect', 'Position',[144 4 130 24], ...
        'BackgroundColor',[0.6 0.2 0.2], 'ForegroundColor','w', ...
        'FontSize',9, 'Callback', @(~,~) onDisconnect(), 'Enable','off');

%% ====================================================================
%  FLIGHT BUTTONS  (top-center)
%  ====================================================================
    panelFlight = uipanel(app.fig, 'Title','Flight', ...
        'Units','pixels', 'Position',[300 590 430 80], ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor','w', ...
        'HighlightColor',[0.4 0.4 0.5], 'FontSize',10);

    app.btnTakeoff = uicontrol(panelFlight, 'Style','pushbutton', ...
        'String','TAKEOFF', 'Position',[10 20 75 40], ...
        'BackgroundColor',[0.2 0.6 0.9], 'ForegroundColor','w', ...
        'FontSize',10, 'FontWeight','bold', 'Enable','off', ...
        'Callback', @(~,~) onTakeoff());

    app.btnLand = uicontrol(panelFlight, 'Style','pushbutton', ...
        'String','LAND', 'Position',[90 20 70 40], ...
        'BackgroundColor',[0.9 0.7 0.1], 'ForegroundColor','k', ...
        'FontSize',10, 'FontWeight','bold', 'Enable','off', ...
        'Callback', @(~,~) onLand());

    app.btnEstop = uicontrol(panelFlight, 'Style','pushbutton', ...
        'String','E-STOP', 'Position',[165 20 70 40], ...
        'BackgroundColor',[0.9 0.15 0.15], 'ForegroundColor','w', ...
        'FontSize',10, 'FontWeight','bold', 'Enable','off', ...
        'Callback', @(~,~) onEstop());

    app.btnMission = uicontrol(panelFlight, 'Style','pushbutton', ...
        'String','Mission Planner', 'Position',[240 20 100 40], ...
        'BackgroundColor',[0.45 0.25 0.65], 'ForegroundColor','w', ...
        'FontSize',9, 'FontWeight','bold', 'Enable','off', ...
        'Callback', @(~,~) onMission());

    uicontrol(panelFlight, 'Style','text', 'String','Speed:', ...
        'Position',[348 35 40 18], 'FontSize',9, ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor',[0.8 0.8 0.8]);
    app.speedMenu = uicontrol(panelFlight, 'Style','popupmenu', ...
        'String',{'Slow','Medium','Fast'}, 'Value',2, ...
        'Position',[348 12 75 28], 'FontSize',9, ...
        'Callback', @(src,~) onSpeedChange(src));

%% ====================================================================
%  STATUS PANEL  (top-right)
%  ====================================================================
    panelStatus = uipanel(app.fig, 'Title','Status', ...
        'Units','pixels', 'Position',[740 590 350 80], ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor','w', ...
        'HighlightColor',[0.4 0.4 0.5], 'FontSize',10);

    app.lblBattery = uicontrol(panelStatus, 'Style','text', ...
        'String','Battery: ---%', 'Position',[10 35 130 22], ...
        'FontSize',11, 'FontWeight','bold', ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor',[0.4 0.9 0.4]);

    app.lblFlight = uicontrol(panelStatus, 'Style','text', ...
        'String','Flight: ---', 'Position',[10 10 130 22], ...
        'FontSize',10, 'BackgroundColor',[0.2 0.2 0.24], ...
        'ForegroundColor',[0.7 0.7 0.8]);

    app.lblGamepad = uicontrol(panelStatus, 'Style','text', ...
        'String',['Pad: ' app.joyName], 'Position',[140 35 200 22], ...
        'FontSize',8, 'BackgroundColor',[0.2 0.2 0.24], ...
        'ForegroundColor',[0.6 0.6 0.7], 'HorizontalAlignment','left');

    app.lblControls = uicontrol(panelStatus, 'Style','text', ...
        'String','R:  0  P:  0  Y:  0  T:  0', ...
        'Position',[140 10 200 22], 'FontSize',9, ...
        'FontName','Consolas', ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor',[0.9 0.9 0.5]);

%% ====================================================================
%  ATTITUDE INDICATOR  (center-left)
%  ====================================================================
    app.axAtt = axes(app.fig, 'Units','pixels', 'Position',[30 250 300 310], ...
        'Color',[0.12 0.12 0.15], 'XColor','none', 'YColor','none', ...
        'XLim',[-1 1], 'YLim',[-1 1], 'DataAspectRatio',[1 1 1]);
    title(app.axAtt, 'Attitude', 'Color','w', 'FontSize',11);
    hold(app.axAtt, 'on');

    % Draw initial horizon
    app.hSky    = fill(app.axAtt, [-2 2 2 -2], [0 0 2 2], ...
        [0.3 0.55 0.85], 'EdgeColor','none');
    app.hGround = fill(app.axAtt, [-2 2 2 -2], [-2 -2 0 0], ...
        [0.55 0.35 0.15], 'EdgeColor','none');
    app.hHorizon = plot(app.axAtt, [-2 2], [0 0], 'w-', 'LineWidth',2);

    % Aircraft reference symbol
    plot(app.axAtt, [-0.35 -0.1], [0 0], 'y-', 'LineWidth',3);
    plot(app.axAtt, [0.1 0.35], [0 0], 'y-', 'LineWidth',3);
    plot(app.axAtt, 0, 0, 'yo', 'MarkerSize',6, 'LineWidth',2);

    % Pitch ladder lines
    for p = [-20 -10 10 20]
        y = p / 45;
        app.(['pitchLine' num2str(p+30)]) = plot(app.axAtt, ...
            [-0.2 0.2], [y y], 'w-', 'LineWidth',1);
    end

    % Roll indicator arc
    th = linspace(pi/6, 5*pi/6, 30);
    plot(app.axAtt, 0.85*cos(th), 0.85*sin(th), 'w-', 'LineWidth',1);
    % Roll pointer (will be updated)
    app.hRollPtr = plot(app.axAtt, 0, 0.85, 'wv', 'MarkerSize',8, ...
        'MarkerFaceColor','w');

    % Heading text
    app.hYawText = text(app.axAtt, 0, -0.9, 'HDG: 0°', ...
        'Color','w', 'FontSize',10, 'HorizontalAlignment','center', ...
        'FontWeight','bold');

    xlim(app.axAtt, [-1 1]); ylim(app.axAtt, [-1 1]);

%% ====================================================================
%  ALTITUDE PLOT  (center-right)
%  ====================================================================
    app.axAlt = axes(app.fig, 'Units','pixels', 'Position',[390 280 340 250], ...
        'Color',[0.12 0.12 0.15], 'XColor',[0.6 0.6 0.7], ...
        'YColor',[0.6 0.6 0.7], 'GridColor',[0.3 0.3 0.35]);
    title(app.axAlt, 'Altitude', 'Color','w', 'FontSize',11);
    xlabel(app.axAlt, 'Time (s)', 'Color',[0.6 0.6 0.7]);
    ylabel(app.axAlt, 'Height (mm)', 'Color',[0.6 0.6 0.7]);
    grid(app.axAlt, 'on'); hold(app.axAlt, 'on');
    app.hAltLine = plot(app.axAlt, NaN, NaN, 'c-', 'LineWidth',1.5);

%% ====================================================================
%  SENSOR READOUTS  (right side)
%  ====================================================================
    panelSensor = uipanel(app.fig, 'Title','Sensors', ...
        'Units','pixels', 'Position',[770 280 310 250], ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor','w', ...
        'HighlightColor',[0.4 0.4 0.5], 'FontSize',10);

    labels = {'Roll:', 'Pitch:', 'Yaw:', 'Height:', 'Front Range:', ...
              'Accel X:', 'Accel Y:', 'Accel Z:'};
    fields = {'sRoll','sPitch','sYaw','sHeight','sFront', ...
              'sAccX','sAccY','sAccZ'};
    for k = 1:numel(labels)
        yy = 200 - (k-1)*25;
        uicontrol(panelSensor, 'Style','text', 'String',labels{k}, ...
            'Position',[10 yy 80 20], 'FontSize',9, ...
            'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor',[0.6 0.6 0.7], ...
            'HorizontalAlignment','right');
        app.(fields{k}) = uicontrol(panelSensor, 'Style','text', ...
            'String','---', 'Position',[95 yy 80 20], 'FontSize',10, ...
            'FontName','Consolas', 'FontWeight','bold', ...
            'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor','w', ...
            'HorizontalAlignment','left');
    end

%% ====================================================================
%  LED CONTROL  (bottom-left)
%  ====================================================================
    panelLED = uipanel(app.fig, 'Title','Drone LED', ...
        'Units','pixels', 'Position',[10 130 280 110], ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor','w', ...
        'HighlightColor',[0.4 0.4 0.5], 'FontSize',10);

    uicontrol(panelLED, 'Style','text', 'String','R', ...
        'Position',[10 60 15 18], 'FontSize',9, ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor',[1 0.3 0.3]);
    app.sliderR = uicontrol(panelLED, 'Style','slider', ...
        'Min',0, 'Max',255, 'Value',0, ...
        'Position',[28 62 110 18], 'SliderStep',[1/255 10/255]);

    uicontrol(panelLED, 'Style','text', 'String','G', ...
        'Position',[10 38 15 18], 'FontSize',9, ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor',[0.3 1 0.3]);
    app.sliderG = uicontrol(panelLED, 'Style','slider', ...
        'Min',0, 'Max',255, 'Value',0, ...
        'Position',[28 40 110 18], 'SliderStep',[1/255 10/255]);

    uicontrol(panelLED, 'Style','text', 'String','B', ...
        'Position',[10 16 15 18], 'FontSize',9, ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor',[0.3 0.3 1]);
    app.sliderB = uicontrol(panelLED, 'Style','slider', ...
        'Min',0, 'Max',255, 'Value',0, ...
        'Position',[28 18 110 18], 'SliderStep',[1/255 10/255]);

    app.ledPreview = uicontrol(panelLED, 'Style','text', 'String','', ...
        'Position',[148 38 30 30], 'BackgroundColor',[0 0 0]);

    uicontrol(panelLED, 'Style','pushbutton', 'String','Set', ...
        'Position',[185 50 40 28], 'FontSize',9, ...
        'BackgroundColor',[0.3 0.5 0.7], 'ForegroundColor','w', ...
        'Callback', @(~,~) onSetLED());

    uicontrol(panelLED, 'Style','pushbutton', 'String','Off', ...
        'Position',[230 50 40 28], 'FontSize',9, ...
        'BackgroundColor',[0.4 0.4 0.4], 'ForegroundColor','w', ...
        'Callback', @(~,~) onLEDOff());

    % Preset colour buttons
    presets = {[255 0 0],[0 255 0],[0 0 255],[255 255 0],[255 0 255],[0 255 255],[255 255 255]};
    for k = 1:numel(presets)
        c = presets{k};
        uicontrol(panelLED, 'Style','pushbutton', 'String','', ...
            'Position',[148+(k-1)*18 15 16 18], ...
            'BackgroundColor', c/255, ...
            'Callback', @(~,~) onPresetLED(c));
    end

%% ====================================================================
%  DATA LOGGING  (bottom-center)
%  ====================================================================
    panelLog = uipanel(app.fig, 'Title','Data Logging', ...
        'Units','pixels', 'Position',[300 130 340 110], ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor','w', ...
        'HighlightColor',[0.4 0.4 0.5], 'FontSize',10);

    app.btnLogStart = uicontrol(panelLog, 'Style','togglebutton', ...
        'String','Start Logging', 'Position',[10 55 100 30], ...
        'FontSize',9, 'BackgroundColor',[0.3 0.6 0.3], ...
        'ForegroundColor','w', 'Callback', @(src,~) onToggleLog(src));

    app.btnExportCSV = uicontrol(panelLog, 'Style','pushbutton', ...
        'String','Export CSV', 'Position',[120 55 80 30], ...
        'FontSize',9, 'BackgroundColor',[0.3 0.4 0.6], ...
        'ForegroundColor','w', 'Callback', @(~,~) onExportCSV());

    app.btnExportMAT = uicontrol(panelLog, 'Style','pushbutton', ...
        'String','Export MAT', 'Position',[210 55 80 30], ...
        'FontSize',9, 'BackgroundColor',[0.3 0.4 0.6], ...
        'ForegroundColor','w', 'Callback', @(~,~) onExportMAT());

    app.lblLogCount = uicontrol(panelLog, 'Style','text', ...
        'String','Samples: 0', 'Position',[10 25 150 20], ...
        'FontSize',10, 'BackgroundColor',[0.2 0.2 0.24], ...
        'ForegroundColor',[0.8 0.8 0.5], 'HorizontalAlignment','left');

    app.lblLogDuration = uicontrol(panelLog, 'Style','text', ...
        'String','Duration: 0.0s', 'Position',[10 5 150 20], ...
        'FontSize',10, 'BackgroundColor',[0.2 0.2 0.24], ...
        'ForegroundColor',[0.7 0.7 0.7], 'HorizontalAlignment','left');

%% ====================================================================
%  KEYBOARD LEGEND  (bottom-right)
%  ====================================================================
    panelKeys = uipanel(app.fig, 'Title','Keyboard Controls', ...
        'Units','pixels', 'Position',[650 130 430 110], ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor','w', ...
        'HighlightColor',[0.4 0.4 0.5], 'FontSize',10);

    keyText = sprintf([ ...
        ' W/S  Arrows : Pitch        Q/E : Yaw\n' ...
        ' A/D  Arrows : Roll         Z/X : Throttle\n' ...
        ' SPACE : Takeoff/Land       ESC : E-Stop\n' ...
        ' 1/2/3 : Speed preset']);
    uicontrol(panelKeys, 'Style','text', 'String',keyText, ...
        'Position',[10 5 410 80], 'FontSize',9, 'FontName','Consolas', ...
        'BackgroundColor',[0.2 0.2 0.24], 'ForegroundColor',[0.65 0.65 0.7], ...
        'HorizontalAlignment','left');

%% ====================================================================
%  BOTTOM STATUS BAR
%  ====================================================================
    app.lblStatus = uicontrol(app.fig, 'Style','text', ...
        'String','Ready — connect the controller to begin.', ...
        'Position',[10 75 1080 50], 'FontSize',10, ...
        'BackgroundColor',[0.12 0.12 0.14], 'ForegroundColor',[0.5 0.8 0.5], ...
        'HorizontalAlignment','left');

    % Battery bar (visual)
    app.axBat = axes(app.fig, 'Units','pixels', 'Position',[30 555 240 18], ...
        'XLim',[0 100], 'YLim',[0 1], 'XColor','none', 'YColor','none', ...
        'Color',[0.3 0.3 0.35]);
    app.hBatBar = fill(app.axBat, [0 0 0 0], [0 1 1 0], [0.3 0.8 0.3], ...
        'EdgeColor','none');

    % First port scan (done here so its message lands in the status bar)
    refreshPorts();

%% ====================================================================
%  START TIMERS
%  ====================================================================
    app.ctrlTimer = timer('ExecutionMode','fixedRate', 'Period',0.05, ...
        'Tag','CoDroneApp', ...
        'TimerFcn', @(~,~) controlLoop(), 'ErrorFcn', @(~,e) timerError(e));
    app.sensorTimer = timer('ExecutionMode','fixedRate', 'Period',0.20, ...
        'Tag','CoDroneApp', ...
        'TimerFcn', @(~,~) sensorLoop(), 'ErrorFcn', @(~,e) timerError(e));

    start(app.ctrlTimer);
    start(app.sensorTimer);

%% ====================================================================
%  CALLBACK: REFRESH PORTS
%  ====================================================================
    function refreshPorts()
        % List every port with what it is, flag busy ones, and pre-select
        % the controller by its USB ID (0483), the way Robolink's own
        % library finds it. Taking the first port in the list picked the
        % wrong one on computers with other serial ports.
        prevName = '';
        v = get(app.portMenu, 'Value');
        if v >= 1 && v <= numel(app.portNames)
            prevName = app.portNames{v};
        end

        ports = CoDroneEDU.findPorts();
        if isempty(ports)
            app.portNames = {};
            app.portFree  = false(1,0);
            set(app.portMenu, 'String', {'(none)'}, 'Value', 1);
            setStatus(['No serial ports found. Check that the controller is switched ' ...
                'on and the USB cable carries data, then click refresh.'], [1 0.6 0.3]);
            return
        end

        names   = {ports.Name};
        isFree  = [ports.IsAvailable];
        isCtrl  = [ports.IsCoDrone];
        labels  = cell(1, numel(ports));
        for k = 1:numel(ports)
            lab = names{k};
            if ~isempty(ports(k).Description)
                lab = sprintf('%s  %s', lab, ports(k).Description);
            end
            if ~isFree(k)
                if app.connected && strcmp(names{k}, app.drone.PortName)
                    lab = [lab ' (connected)'];
                else
                    lab = [lab ' (in use)'];
                end
            end
            labels{k} = lab;
        end

        % Keep the user's choice; otherwise the controller; otherwise any
        % free port (findPorts puts USB serial ports first)
        sel = find(strcmp(names, prevName), 1);
        if isempty(sel); sel = find(isCtrl & isFree, 1); end
        if isempty(sel); sel = find(isFree, 1); end
        if isempty(sel); sel = 1; end

        app.portNames = names;
        app.portFree  = isFree;
        set(app.portMenu, 'String', labels, 'Value', sel);

        if app.connected
            return
        end
        if any(isCtrl & isFree)
            setStatus(sprintf('Controller found on %s. Click Connect.', ...
                names{find(isCtrl & isFree, 1)}), [0.5 0.8 1]);
        elseif any(isCtrl)
            setStatus(sprintf(['The controller (%s) is open in another program: Blockly, ' ...
                'a Python script, or an older CoDroneApp window. Close it, then click refresh.'], ...
                names{find(isCtrl, 1)}), [1 0.6 0.3]);
        elseif any(isFree)
            setStatus(sprintf(['Ports: %s. None reports the controller''s USB ID; ' ...
                'pick the USB one.'], strjoin(labels, ', ')), [1 0.8 0.4]);
        else
            setStatus(sprintf(['%s is open in another program (Blockly, a Python ' ...
                'script, or an older CoDroneApp window). Close it, then click refresh.'], ...
                strjoin(names(~isFree), ', ')), [1 0.6 0.3]);
        end
    end

%% ====================================================================
%  CALLBACK: CONNECT / DISCONNECT
%  ====================================================================
    function onConnect()
        % A failed attempt can leave a half-open port behind. Let it go
        % before re-scanning, otherwise it shows up as "in use" by us.
        releaseDrone();
        refreshPorts();

        if isempty(app.portNames)
            return                              % refreshPorts said why
        end
        idx = get(app.portMenu, 'Value');
        portStr = app.portNames{idx};
        if ~app.portFree(idx)
            setStatus(sprintf(['%s is open in another program. Close Blockly, any ' ...
                'Python script using the drone, or older CoDroneApp windows, then ' ...
                'click refresh.'], portStr), [1 0.6 0.3]);
            return
        end

        setStatus(sprintf('Connecting to %s...', portStr), [1 1 0.5]);
        drawnow;
        try
            app.drone = CoDroneEDU(Verbose=false);
            app.drone.connect(portStr);
        catch ex
            releaseDrone();
            setStatus(['Connect failed: ' strrep(ex.message, newline, ' ')], [1 0.3 0.3]);
            return
        end
        app.connected = true;

        set(app.btnConnect,    'Enable','off');
        set(app.btnDisconnect, 'Enable','on');
        set(app.btnTakeoff,    'Enable','on');
        set(app.btnLand,       'Enable','on');
        set(app.btnEstop,      'Enable','on');
        set(app.btnMission,    'Enable','on');

        if strcmp(app.drone.LinkStatus, 'ready')
            setStatus(sprintf('Connected on %s.', portStr), [0.3 1 0.3]);
        else
            % Controller is there but the drone isn't ready. Stay connected:
            % the drone starts answering once it is on and paired.
            setStatus(app.drone.LinkMessage, [1 0.7 0.2]);
        end
    end

    function releaseDrone()
        % Close the serial port no matter what state the last attempt left
        if ~isempty(app.drone)
            try app.drone.close(); catch; end
        end
        app.drone     = [];
        app.connected = false;
        app.flying    = false;
    end

    function closeMissionWindows()
        % The mission planner shares this drone object, so it goes too
        mf = findall(groot, 'Type','figure', 'Tag','CoDroneMission');
        if ~isempty(mf); close(mf); end
    end

    function onDisconnect()
        try closeMissionWindows(); catch; end
        releaseDrone();

        set(app.btnConnect,    'Enable','on');
        set(app.btnDisconnect, 'Enable','off');
        set(app.btnTakeoff,    'Enable','off');
        set(app.btnLand,       'Enable','off');
        set(app.btnEstop,      'Enable','off');
        set(app.btnMission,    'Enable','off');

        setStatus('Disconnected.', [0.7 0.7 0.7]);
    end

%% ====================================================================
%  CALLBACK: FLIGHT COMMANDS
%  ====================================================================
    function onTakeoff()
        if ~app.connected; return; end
        setStatus('Taking off...', [0.5 0.8 1]);
        drawnow;
        try
            app.drone.takeoff();
            app.flying = true;
            setStatus('Airborne — use controls to fly.', [0.3 1 0.5]);
        catch ex
            setStatus(['Takeoff failed: ' ex.message], [1 0.3 0.3]);
        end
    end

    function onLand()
        if ~app.connected; return; end
        setStatus('Landing...', [1 0.9 0.3]);
        drawnow;
        try
            app.drone.land();
            app.flying = false;
            setStatus('Landed safely.', [0.3 1 0.3]);
        catch ex
            setStatus(['Land failed: ' ex.message], [1 0.3 0.3]);
        end
    end

    function onEstop()
        if ~app.connected; return; end
        try
            app.drone.emergency_stop();
        catch
        end
        app.flying = false;
        app.roll = 0; app.pitch = 0; app.yaw = 0; app.throttle = 0;
        setStatus('EMERGENCY STOP!', [1 0.1 0.1]);
    end

    function onSpeedChange(src)
        level = get(src, 'Value');
        app.speedLevel = level;
        if app.connected
            try
                app.drone.speed_change(level);
            catch
            end
        end
    end

    function onMission()
        if ~app.connected; return; end
        try
            CoDroneMission(app.drone);
        catch ex
            setStatus(['Mission planner error: ' ex.message], [1 0.3 0.3]);
        end
    end


%% ====================================================================
%  CALLBACK: LED
%  ====================================================================
    function onSetLED()
        if ~app.connected; return; end
        r = uint8(round(get(app.sliderR, 'Value')));
        g = uint8(round(get(app.sliderG, 'Value')));
        b = uint8(round(get(app.sliderB, 'Value')));
        try
            app.drone.set_drone_LED(r, g, b, 255);
        catch
        end
    end

    function onLEDOff()
        if ~app.connected; return; end
        try
            app.drone.drone_LED_off();
        catch
        end
        set(app.sliderR, 'Value', 0);
        set(app.sliderG, 'Value', 0);
        set(app.sliderB, 'Value', 0);
    end

    function onPresetLED(rgb)
        set(app.sliderR, 'Value', rgb(1));
        set(app.sliderG, 'Value', rgb(2));
        set(app.sliderB, 'Value', rgb(3));
        onSetLED();
    end

%% ====================================================================
%  CALLBACK: LOGGING
%  ====================================================================
    function onToggleLog(src)
        if get(src, 'Value')
            app.logging  = true;
            app.logData  = [];
            app.logCount = 0;
            app.logT0    = tic;
            set(src, 'String','Stop Logging', 'BackgroundColor',[0.8 0.2 0.2]);
            setStatus('Logging started.', [0.5 1 0.5]);
        else
            app.logging = false;
            set(src, 'String','Start Logging', 'BackgroundColor',[0.3 0.6 0.3]);
            setStatus(sprintf('Logging stopped. %d samples recorded.', app.logCount), ...
                [0.5 0.8 1]);
        end
    end

    function onExportCSV()
        if isempty(app.logData)
            setStatus('No data to export.', [1 0.6 0.3]);
            return
        end
        [fname, fpath] = uiputfile('*.csv', 'Export CSV', 'codrone_log.csv');
        if isequal(fname, 0); return; end
        T = struct2table(app.logData);
        writetable(T, fullfile(fpath, fname));
        setStatus(sprintf('Exported %d samples to %s', app.logCount, fname), [0.3 1 0.5]);
    end

    function onExportMAT()
        if isempty(app.logData)
            setStatus('No data to export.', [1 0.6 0.3]);
            return
        end
        [fname, fpath] = uiputfile('*.mat', 'Export MAT', 'codrone_log.mat');
        if isequal(fname, 0); return; end
        logData = app.logData; %#ok<NASGU>
        save(fullfile(fpath, fname), 'logData');
        setStatus(sprintf('Exported %d samples to %s', app.logCount, fname), [0.3 1 0.5]);
    end

%% ====================================================================
%  KEYBOARD INPUT
%  ====================================================================
    function onKeyPress(evt)
        k = lower(evt.Key);
        app.keys(k) = true;

        % Immediate actions
        switch k
            case 'space'
                if app.connected
                    if app.flying
                        onLand();
                    else
                        onTakeoff();
                    end
                end
            case 'escape'
                onEstop();
            case '1', app.speedLevel=1; set(app.speedMenu,'Value',1); onSpeedChange(app.speedMenu);
            case '2', app.speedLevel=2; set(app.speedMenu,'Value',2); onSpeedChange(app.speedMenu);
            case '3', app.speedLevel=3; set(app.speedMenu,'Value',3); onSpeedChange(app.speedMenu);
        end
    end

    function onKeyRelease(evt)
        k = lower(evt.Key);
        if app.keys.isKey(k)
            app.keys(k) = false;
        end
    end

    function held = isKeyHeld(keyName)
        held = app.keys.isKey(keyName) && app.keys(keyName);
    end

%% ====================================================================
%  CONTROL LOOP  (~20 Hz)
%  ====================================================================
    function controlLoop()
        if ~isvalid(app.fig); return; end

        % --- Gamepad input ---
        joyRoll = 0; joyPitch = 0; joyYaw = 0; joyThrottle = 0;
        joyBtnA = false; joyBtnB = false; joyBtnX = false;

        if ~isempty(app.joy)
            try
                ax = axis(app.joy);
                bn = button(app.joy);
                % Typical mapping: ax(1)=LX, ax(2)=LY, ax(3)=RX(or Z), ax(4)=RY
                deadzone = 0.15;
                joyRoll     = applyDeadzone(ax(1), deadzone) * 100;
                joyPitch    = -applyDeadzone(ax(2), deadzone) * 100; % invert Y
                if numel(ax) >= 4
                    joyYaw      = applyDeadzone(ax(3), deadzone) * 100;
                    joyThrottle = -applyDeadzone(ax(4), deadzone) * 100;
                elseif numel(ax) >= 3
                    joyYaw      = applyDeadzone(ax(3), deadzone) * 100;
                end
                if numel(bn) >= 1; joyBtnA = bn(1); end
                if numel(bn) >= 2; joyBtnB = bn(2); end
                if numel(bn) >= 3; joyBtnX = bn(3); end
            catch
            end
        end

        % Gamepad buttons
        if joyBtnA && app.connected && ~app.flying; onTakeoff(); end
        if joyBtnB && app.connected && app.flying;  onLand();    end
        if joyBtnX && app.connected;                onEstop();   end

        % --- Keyboard input (with ramping) ---
        rampRate = 12;  % per tick (at 20Hz = ramps to 100 in ~0.4s)
        kbRoll = 0; kbPitch = 0; kbYaw = 0; kbThrottle = 0;

        if isKeyHeld('d')          || isKeyHeld('rightarrow'); kbRoll =  100; end
        if isKeyHeld('a')          || isKeyHeld('leftarrow');  kbRoll = -100; end
        if isKeyHeld('w')          || isKeyHeld('uparrow');    kbPitch = 100; end
        if isKeyHeld('s')          || isKeyHeld('downarrow');  kbPitch =-100; end
        if isKeyHeld('e');                                      kbYaw   = 100; end
        if isKeyHeld('q');                                      kbYaw   =-100; end
        if isKeyHeld('x');                                      kbThrottle= 100; end
        if isKeyHeld('z');                                      kbThrottle=-100; end

        % Speed scaling
        speedScale = [0.4, 0.7, 1.0];
        sc = speedScale(app.speedLevel);

        % Combine gamepad + keyboard (gamepad takes priority if non-zero)
        targetRoll     = clampVal(chooseInput(joyRoll,     kbRoll)     * sc);
        targetPitch    = clampVal(chooseInput(joyPitch,    kbPitch)    * sc);
        targetYaw      = clampVal(chooseInput(joyYaw,      kbYaw)      * sc);
        targetThrottle = clampVal(chooseInput(joyThrottle, kbThrottle) * sc);

        % Smooth ramp current values toward targets
        app.roll     = rampTo(app.roll,     targetRoll,     rampRate);
        app.pitch    = rampTo(app.pitch,    targetPitch,    rampRate);
        app.yaw      = rampTo(app.yaw,      targetYaw,      rampRate);
        app.throttle = rampTo(app.throttle, targetThrottle, rampRate);

        % Send to drone
        if app.connected && app.flying
            try
                app.drone.sendControl( ...
                    int8(round(app.roll)), ...
                    int8(round(app.pitch)), ...
                    int8(round(app.yaw)), ...
                    int8(round(app.throttle)));
            catch
            end
        end

        % Update LED preview
        try
            set(app.ledPreview, 'BackgroundColor', ...
                [get(app.sliderR,'Value') get(app.sliderG,'Value') ...
                 get(app.sliderB,'Value')] / 255);
        catch
        end

        % Update control readout
        try
            set(app.lblControls, 'String', sprintf( ...
                'R:%4d  P:%4d  Y:%4d  T:%4d', ...
                round(app.roll), round(app.pitch), ...
                round(app.yaw), round(app.throttle)));
        catch
        end
    end

%% ====================================================================
%  SENSOR LOOP  (~5 Hz)
%  ====================================================================
    function sensorLoop()
        if ~isvalid(app.fig) || ~app.connected; return; end

        try
            % State
            st = app.drone.getState();
            app.battery = double(st.battery);
            mf = st.modeFlight;
            modeNames = containers.Map( ...
                {0, 16, 17, 18, 19, 20, 32, 48, 49, 64}, ...
                {'None','Ready','Start','TakeOff','Flight','Landing', ...
                 'Stop','Accident','Error','Test'});
            if modeNames.isKey(double(mf))
                app.flightMode = modeNames(double(mf));
            else
                app.flightMode = sprintf('0x%02X', mf);
            end

            % Attitude
            att = app.drone.get_attitude();
            app.attRoll  = att.roll;
            app.attPitch = att.pitch;
            app.attYaw   = att.yaw;

            % Range
            rng = app.drone.get_range();
            app.height     = rng.bottom;
            app.rangeFront = rng.front;

            % Motion (for logging)
            mot = app.drone.get_motion();
        catch
            mot = struct('accelX',0,'accelY',0,'accelZ',0);
        end

        % --- Update GUI ---
        try
            % Battery
            set(app.lblBattery, 'String', sprintf('Battery: %d%%', app.battery));
            if app.battery > 30
                set(app.lblBattery, 'ForegroundColor', [0.4 0.9 0.4]);
            elseif app.battery > 15
                set(app.lblBattery, 'ForegroundColor', [1 0.8 0.2]);
            else
                set(app.lblBattery, 'ForegroundColor', [1 0.2 0.2]);
            end
            set(app.hBatBar, 'XData', [0 app.battery app.battery 0]);

            % Flight mode
            set(app.lblFlight, 'String', ['Flight: ' app.flightMode]);

            % Sensor values
            set(app.sRoll,   'String', sprintf('%d°', app.attRoll));
            set(app.sPitch,  'String', sprintf('%d°', app.attPitch));
            set(app.sYaw,    'String', sprintf('%d°', app.attYaw));
            set(app.sHeight, 'String', sprintf('%d mm', app.height));
            set(app.sFront,  'String', sprintf('%d mm', app.rangeFront));
            set(app.sAccX,   'String', sprintf('%d', mot.accelX));
            set(app.sAccY,   'String', sprintf('%d', mot.accelY));
            set(app.sAccZ,   'String', sprintf('%d', mot.accelZ));

            % Attitude indicator
            updateAttitudeDisplay(app.attRoll, app.attPitch, app.attYaw);

            % Altitude history
            app.histIdx = app.histIdx + 1;
            idx = mod(app.histIdx-1, app.histLen) + 1;
            app.histAlt(idx) = app.height;
            app.histTime(idx) = toc(app.logT0);
            if app.histIdx >= app.histLen
                order = [idx+1:app.histLen, 1:idx];
                set(app.hAltLine, 'XData', app.histTime(order), ...
                    'YData', app.histAlt(order));
            else
                set(app.hAltLine, 'XData', app.histTime(1:app.histIdx), ...
                    'YData', app.histAlt(1:app.histIdx));
            end
        catch
        end

        % --- Data logging ---
        if app.logging
            app.logCount = app.logCount + 1;
            entry.time      = toc(app.logT0);
            entry.battery   = app.battery;
            entry.roll      = app.attRoll;
            entry.pitch     = app.attPitch;
            entry.yaw       = app.attYaw;
            entry.height    = app.height;
            entry.rangeFront = app.rangeFront;
            entry.accelX    = mot.accelX;
            entry.accelY    = mot.accelY;
            entry.accelZ    = mot.accelZ;
            entry.cmdRoll   = app.roll;
            entry.cmdPitch  = app.pitch;
            entry.cmdYaw    = app.yaw;
            entry.cmdThrottle = app.throttle;

            if isempty(app.logData)
                app.logData = entry;
            else
                app.logData(end+1) = entry;
            end

            try
                set(app.lblLogCount, 'String', ...
                    sprintf('Samples: %d', app.logCount));
                set(app.lblLogDuration, 'String', ...
                    sprintf('Duration: %.1fs', entry.time));
            catch
            end
        end
    end

%% ====================================================================
%  ATTITUDE DISPLAY UPDATE
%  ====================================================================
    function updateAttitudeDisplay(rollDeg, pitchDeg, yawDeg)
        % Clamp for display
        rollRad = deg2rad(max(-60, min(60, rollDeg)));
        pitchNorm = max(-45, min(45, pitchDeg)) / 45;  % -1..1

        % Rotate sky/ground polygons
        cosR = cos(rollRad); sinR = sin(rollRad);
        yShift = pitchNorm * 0.8;

        % Sky polygon (above horizon)
        skyY = [yShift yShift yShift+2 yShift+2];
        skyX = [-2 2 2 -2];
        [skyXr, skyYr] = rotatePoints(skyX, skyY, cosR, sinR);
        set(app.hSky, 'XData', skyXr, 'YData', skyYr);

        % Ground polygon (below horizon)
        gndY = [yShift-2 yShift-2 yShift yShift];
        gndX = [-2 2 2 -2];
        [gndXr, gndYr] = rotatePoints(gndX, gndY, cosR, sinR);
        set(app.hGround, 'XData', gndXr, 'YData', gndYr);

        % Horizon line
        hx = [-1.5 1.5]; hy = [yShift yShift];
        [hxr, hyr] = rotatePoints(hx, hy, cosR, sinR);
        set(app.hHorizon, 'XData', hxr, 'YData', hyr);

        % Roll pointer
        ptrAngle = pi/2 - rollRad;
        set(app.hRollPtr, 'XData', 0.85*cos(ptrAngle), ...
            'YData', 0.85*sin(ptrAngle));

        % Heading text
        set(app.hYawText, 'String', sprintf('HDG: %d°', yawDeg));
    end

    function [xr, yr] = rotatePoints(x, y, cosR, sinR)
        xr =  x * cosR + y * sinR;
        yr = -x * sinR + y * cosR;
    end

%% ====================================================================
%  HELPER FUNCTIONS
%  ====================================================================
    function v = applyDeadzone(v, dz)
        if abs(v) < dz; v = 0;
        else; v = sign(v) * (abs(v)-dz) / (1-dz);
        end
    end

    function v = clampVal(v)
        v = max(-100, min(100, v));
    end

    function v = rampTo(current, target, rate)
        diff = target - current;
        if abs(diff) <= rate
            v = target;
        else
            v = current + sign(diff) * rate;
        end
    end

    function v = chooseInput(gamepad, keyboard)
        if abs(gamepad) > 5
            v = gamepad;
        else
            v = keyboard;
        end
    end

    function setStatus(msg, color)
        try
            set(app.lblStatus, 'String', msg, 'ForegroundColor', color);
        catch
        end
    end

    function timerError(e)
        fprintf(2, 'Timer error: %s\n', e.Data.messageID);
    end

%% ====================================================================
%  CLEANUP
%  ====================================================================
    function onClose()
        try stop(app.ctrlTimer);   delete(app.ctrlTimer);   catch; end
        try stop(app.sensorTimer); delete(app.sensorTimer); catch; end
        try closeMissionWindows(); catch; end
        try
            if app.connected && ~isempty(app.drone)
                app.drone.sendControl(0,0,0,0);
            end
        catch
        end
        releaseDrone();          % closes the port even after a failed connect
        try delete(app.joy); catch; end
        delete(app.fig);
    end

    % Initialise log timer reference
    app.logT0 = tic;
end
