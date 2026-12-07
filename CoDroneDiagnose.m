function CoDroneDiagnose(portName)
%CODRONEDIAGNOSE  Find out why a CoDrone EDU won't connect on this computer.
%
%   CoDroneDiagnose            list the serial ports and check the controller
%   CoDroneDiagnose('COM5')    check one port
%
%   Disconnect in CoDroneApp first (or close it) so the port is free.
%   Nothing takes off: the check only asks the controller and the drone to
%   identify themselves. If you need help, copy everything this prints.

    if nargin < 1
        portName = '';
    end
    portName = char(portName);

    fprintf('\n===== CoDrone EDU connection check =====\n');
    fprintf('MATLAB %s, %s\n', version, computer);
    if ispc
        [~, osv] = system('ver');
        fprintf('%s\n', strtrim(osv));
    end
    try
        if ~isempty(findall(groot, 'Type','figure', 'Tag','CoDroneApp'))
            fprintf(['CoDroneApp is open. If it is connected, click Disconnect ' ...
                'first or its port shows as in use.\n']);
        end
    catch
    end

    % ---- What ports does this computer have? -------------------------
    ports = CoDroneEDU.findPorts();
    fprintf('\nSerial ports:\n');
    if isempty(ports)
        fprintf(['  none. The computer does not see the controller at all.\n' ...
            '  Check that the controller is switched on with its screen lit, and\n' ...
            '  that the USB cable carries data (some only charge). On Windows it\n' ...
            '  should appear in Device Manager under Ports (COM & LPT).\n']);
        return
    end
    for k = 1:numel(ports)
        p = ports(k);
        ids = '';
        if ~isempty(p.VID)
            ids = sprintf('USB %s:%s', p.VID, p.PID);
        end
        use = 'free';
        if ~p.IsAvailable
            use = 'IN USE';
        end
        fprintf('  %-24s %-30s %-15s %s\n', p.Name, p.Description, ids, use);
    end
    if ~any([ports.IsCoDrone])
        fprintf(['  No port has the controller''s USB ID (0483). That can mean the\n' ...
            '  controller is not plugged in, or that this computer would not say.\n']);
    end

    % ---- Which ones to check -----------------------------------------
    if ~isempty(portName)
        toCheck = {portName};
    elseif any([ports.IsCoDrone])
        toCheck = {ports([ports.IsCoDrone]).Name};
    else
        % Opening an outgoing Bluetooth port can hang for many seconds
        maybe = ports(~strcmp({ports.Kind}, 'bluetooth'));
        toCheck = {maybe.Name};
        skipped = ports(strcmp({ports.Kind}, 'bluetooth'));
        for k = 1:numel(skipped)
            fprintf('\nSkipping %s (Bluetooth link)\n', skipped(k).Name);
        end
    end

    % ---- Ask each one ------------------------------------------------
    working = {};
    for k = 1:numel(toCheck)
        name = toCheck{k};
        fprintf('\nChecking %s ...\n', name);
        info = ports(strcmp({ports.Name}, name));
        if ~isempty(info) && ~info(1).IsAvailable
            fprintf(['  Skipped: another program has this port open. Close Blockly,\n' ...
                '  Python scripts using the drone, and CoDroneApp, then run this again.\n']);
            continue
        end
        try
            hs = CoDroneEDU.probe(name);
        catch ex
            fprintf('  Could not open it: %s\n', ex.message);
            continue
        end
        fprintf('  bytes received      %d\n', hs.bytes);
        fprintf('  CoDrone packets     %d  (%d from the controller, %d from the drone)\n', ...
            hs.frames, hs.fromController, hs.fromDrone);
        if hs.crcErrors > 0
            fprintf('  bad checksums       %d\n', hs.crcErrors);
        end
        if hs.controllerModel > 0
            fprintf('  controller model    0x%08X\n', double(hs.controllerModel));
        end
        if hs.droneModel > 0
            fprintf('  drone model         0x%08X\n', double(hs.droneModel));
        end
        if hs.stateFrames > 0
            fprintf('  drone flight mode   %s, battery %d%%\n', hs.modeFlightName, hs.battery);
        end
        if hs.linkModeSent
            fprintf('  switched the controller to LINK mode and asked again\n');
        end
        fprintf('  RESULT: %s\n', strrep(hs.message, ', or run CoDroneDiagnose', ''));
        if strcmp(hs.verdict, 'ready')
            working{end+1} = name; %#ok<AGROW>
        end
    end

    % ---- Bottom line -------------------------------------------------
    fprintf('\n');
    if ~isempty(working)
        fprintf('Works on %s. In CoDroneApp, pick %s in the port list and click Connect.\n', ...
            strjoin(working, ', '), working{1});
    else
        fprintf('No port gave a ready drone. Follow the RESULT line above.\n');
    end
    fprintf('========================================\n\n');
end
