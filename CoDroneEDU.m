classdef CoDroneEDU < handle
    %CODRONEEDU Pure-MATLAB driver for the Robolink CoDrone EDU.
    %
    %   Communicates with the CoDrone EDU Smart Controller over USB serial
    %   at 57600 baud using the proprietary binary packet protocol
    %   reverse-engineered from the official Python codrone-edu v2.8 library.
    %
    %   Requires MATLAB R2019b+ (uses serialport, not the legacy serial).
    %
    %   Quick start:
    %       drone = CoDroneEDU;
    %       drone.connect();        % auto-detects controller
    %       drone.takeoff();
    %       pause(3);
    %       drone.land();
    %       drone.close();
    %
    %   Protocol frame (little-endian):
    %       [0x0A 0x55] [Header 4B] [Payload NB] [CRC16 2B]
    %
    %   Header = [DataType, PayloadLength, FromDevice, ToDevice]
    %
    %   Author : Generated from codrone_edu Python source (Robolink Inc.)
    %   Date   : 2026

    % =====================================================================
    %  CONSTANTS — Protocol Enumerations
    % =====================================================================
    properties (Constant, Access = private)

        % --- Start-of-frame marker ---
        START_BYTE_1 = uint8(0x0A);
        START_BYTE_2 = uint8(0x55);

        % --- DeviceType ---
        DEV_NONE        = uint8(0x00);
        DEV_DRONE       = uint8(0x10);
        DEV_CONTROLLER  = uint8(0x20);
        DEV_LINK        = uint8(0x30);
        DEV_BASE        = uint8(0x70);  % PC / host

        % --- DataType ---
        DT_NONE             = uint8(0x00);
        DT_PING             = uint8(0x01);
        DT_ACK              = uint8(0x02);
        DT_ERROR            = uint8(0x03);
        DT_REQUEST          = uint8(0x04);
        DT_ADDRESS          = uint8(0x06);
        DT_INFORMATION      = uint8(0x07);
        DT_CONTROL          = uint8(0x10);
        DT_COMMAND          = uint8(0x11);
        DT_PAIRING          = uint8(0x12);
        DT_LIGHT_MANUAL     = uint8(0x20);
        DT_LIGHT_MODE       = uint8(0x21);
        DT_LIGHT_EVENT      = uint8(0x22);
        DT_LIGHT_DEFAULT    = uint8(0x23);
        DT_STATE            = uint8(0x40);
        DT_ATTITUDE         = uint8(0x41);
        DT_POSITION         = uint8(0x42);
        DT_ALTITUDE         = uint8(0x43);
        DT_MOTION           = uint8(0x44);
        DT_RANGE            = uint8(0x45);
        DT_FLOW             = uint8(0x46);
        DT_COUNT            = uint8(0x50);
        DT_BIAS             = uint8(0x51);
        DT_TRIM             = uint8(0x52);
        DT_MOTOR            = uint8(0x60);
        DT_BUZZER           = uint8(0x62);
        DT_BUTTON           = uint8(0x70);
        DT_DISPLAY_CLEAR    = uint8(0x80);
        DT_DISPLAY_STRING   = uint8(0x86);

        % --- CommandType ---
        CMD_NONE                = uint8(0x00);
        CMD_STOP                = uint8(0x01);
        CMD_MODE_CTRL_FLIGHT    = uint8(0x02);
        CMD_HEADLESS            = uint8(0x03);
        CMD_CONTROL_SPEED       = uint8(0x04);
        CMD_CLEAR_BIAS          = uint8(0x05);
        CMD_CLEAR_TRIM          = uint8(0x06);
        CMD_FLIGHT_EVENT        = uint8(0x07);
        CMD_SET_DEFAULT         = uint8(0x08);
        CMD_MODE_CONTROLLER     = uint8(0x0A);
        CMD_LINK                = uint8(0x0B);

        % --- ModeController option: LINK = relay the PC's packets to the drone ---
        MODE_CTRL_LINK          = uint8(0x80);

        % --- USB vendor ID of the Smart Controller's chip (STMicroelectronics).
        %     Robolink's own library finds the controller by this ID. ---
        CONTROLLER_VID          = '0483';

        % --- FlightEvent ---
        FE_STOP         = uint8(0x10);
        FE_TAKEOFF      = uint8(0x11);
        FE_LANDING      = uint8(0x12);
        FE_REVERSE      = uint8(0x13);
        FE_FLIP_FRONT   = uint8(0x14);
        FE_FLIP_REAR    = uint8(0x15);
        FE_FLIP_LEFT    = uint8(0x16);
        FE_FLIP_RIGHT   = uint8(0x17);
        FE_RESET_HEADING = uint8(0xA0);

        % --- ModeFlight ---
        MF_NONE     = uint8(0x00);
        MF_READY    = uint8(0x10);
        MF_START    = uint8(0x11);
        MF_TAKEOFF  = uint8(0x12);
        MF_FLIGHT   = uint8(0x13);
        MF_LANDING  = uint8(0x14);
        MF_STOP     = uint8(0x20);

        % --- BuzzerMode ---
        BZ_STOP         = uint8(0);
        BZ_MUTE         = uint8(1);
        BZ_SCALE        = uint8(3);
        BZ_SCALE_RSV    = uint8(4);
        BZ_HZ           = uint8(5);
        BZ_HZ_RSV       = uint8(6);

        % --- LightModeDrone ---
        LM_BODY_HOLD        = uint8(0x22);
        LM_BODY_FLICKER     = uint8(0x23);
        LM_BODY_DIMMING     = uint8(0x25);
        LM_BODY_SUNRISE     = uint8(0x26);
        LM_BODY_SUNSET      = uint8(0x27);
        LM_BODY_RAINBOW     = uint8(0x28);

        % --- CRC16 CCITT lookup table (256 entries) ---
        CRC_TABLE = uint16([ ...
            0, 4129, 8258, 12387, 16516, 20645, 24774, 28903, ...
            33032, 37161, 41290, 45419, 49548, 53677, 57806, 61935, ...
            4657, 528, 12915, 8786, 21173, 17044, 29431, 25302, ...
            37689, 33560, 45947, 41818, 54205, 50076, 62463, 58334, ...
            9314, 13379, 1056, 5121, 25830, 29895, 17572, 21637, ...
            42346, 46411, 34088, 38153, 58862, 62927, 50604, 54669, ...
            13907, 9842, 5649, 1584, 30423, 26358, 22165, 18100, ...
            46939, 42874, 38681, 34616, 63455, 59390, 55197, 51132, ...
            18628, 22757, 26758, 30887, 2112, 6241, 10242, 14371, ...
            51660, 55789, 59790, 63919, 35144, 39273, 43274, 47403, ...
            23285, 19156, 31415, 27286, 6769, 2640, 14899, 10770, ...
            56317, 52188, 64447, 60318, 39801, 35672, 47931, 43802, ...
            27814, 31879, 19684, 23749, 11298, 15363, 3168, 7233, ...
            60846, 64911, 52716, 56781, 44330, 48395, 36200, 40265, ...
            32407, 28342, 24277, 20212, 15891, 11826, 7761, 3696, ...
            65439, 61374, 57309, 53244, 48923, 44858, 40793, 36728, ...
            37256, 33193, 45514, 41451, 53516, 49453, 61774, 57711, ...
            4224, 161, 12482, 8419, 20484, 16421, 28742, 24679, ...
            33721, 37784, 41979, 46042, 49981, 54044, 58239, 62302, ...
            689, 4752, 8947, 13010, 16949, 21012, 25207, 29270, ...
            46570, 42443, 38312, 34185, 62830, 58703, 54572, 50445, ...
            13538, 9411, 5280, 1153, 29798, 25671, 21540, 17413, ...
            42971, 47098, 34713, 38840, 59231, 63358, 50973, 55100, ...
            9939, 14066, 1681, 5808, 26199, 30326, 17941, 22068, ...
            55628, 51565, 63758, 59695, 39368, 35305, 47498, 43435, ...
            22596, 18533, 30726, 26663, 6336, 2273, 14466, 10403, ...
            52093, 56156, 60223, 64286, 35833, 39896, 43963, 48026, ...
            19061, 23124, 27191, 31254, 2801, 6864, 10931, 14994, ...
            64814, 60687, 56684, 52557, 48554, 44427, 40424, 36297, ...
            31782, 27655, 23652, 19525, 15522, 11395, 7392, 3265, ...
            61215, 65342, 53085, 57212, 44955, 49082, 36825, 40952, ...
            28183, 32310, 20053, 24180, 11923, 16050, 3793, 7920  ...
        ]);
    end

    % =====================================================================
    %  PUBLIC PROPERTIES
    % =====================================================================
    properties (SetAccess = private)
        PortName    (1,:) char = ''      % e.g. 'COM3' or '/dev/ttyUSB0'
        IsConnected (1,1) logical = false

        % What answered during connect():
        %   'ready'            the drone answered and is ready to fly
        %   'drone-not-ready'  the drone answered but is not in its Ready state
        %   'no-drone'         the controller answered, the drone did not
        %   'closed'           not connected
        LinkStatus  (1,:) char = 'closed'
        LinkMessage (1,:) char = ''      % LinkStatus in plain words

        ControllerModel (1,1) uint32 = 0 % model numbers the devices report
        DroneModel      (1,1) uint32 = 0 % (0 = not reported)
    end

    % =====================================================================
    %  INTERNAL STATE
    % =====================================================================
    properties (Access = private)
        sp                              % serialport object
        rxBuf       (1,:) uint8 = []    % receive buffer
        lastState   (1,8) uint8 = zeros(1,8,'uint8')
        lastAttitude(1,6) uint8 = zeros(1,6,'uint8')
        lastRange   (1,12) uint8 = zeros(1,12,'uint8')
        lastMotion  (1,18) uint8 = zeros(1,18,'uint8')
        lastTrim    (1,8) uint8 = zeros(1,8,'uint8')
        lastAltitude(1,:) uint8 = []
        lastFlow    (1,:) uint8 = []
        Verbose     (1,1) logical = false
        quiet       (1,1) logical = false   % no console messages (probe)

        % Receive counters, used to say which part failed to answer
        rxStats = struct('bytes',0, 'frames',0, 'crcErrors',0, ...
                         'fromDrone',0, 'fromController',0, 'stateFrames',0)
    end

    % =====================================================================
    %  CONSTRUCTOR / DESTRUCTOR
    % =====================================================================
    methods

        function obj = CoDroneEDU(opts)
            %CODRONEEDU Construct a CoDroneEDU object.
            %   drone = CoDroneEDU
            %   drone = CoDroneEDU(Verbose=true)
            arguments
                opts.Verbose (1,1) logical = false
            end
            obj.Verbose = opts.Verbose;
        end

        function delete(obj)
            obj.close();
        end

    end

    % =====================================================================
    %  CONNECTION
    % =====================================================================
    methods

        function connect(obj, portName)
            %CONNECT Open the serial link and check that the drone answers.
            %   drone.connect()            % find the controller by its USB ID
            %   drone.connect('COM5')      % use this port
            %
            %   Afterwards drone.LinkStatus says what answered ('ready',
            %   'drone-not-ready' or 'no-drone') and drone.LinkMessage says
            %   it in words. If nothing on the port answers like a CoDrone
            %   controller, connect closes the port and throws an error,
            %   because that port is the wrong one.
            arguments
                obj
                portName (1,:) char = ''
            end

            if obj.IsConnected
                warning('CoDroneEDU:AlreadyConnected', 'Already connected.');
                return
            end

            if isempty(portName)
                portName = obj.detectController();   % errors if none found
            end

            obj.openPort(portName);
            try
                hs = obj.handshake();
            catch ex
                obj.close();
                rethrow(ex);
            end

            switch hs.verdict
                case 'ready'
                    obj.LinkStatus  = hs.verdict;
                    obj.LinkMessage = hs.message;
                    obj.say('Connected to CoDrone EDU on %s.  Battery = %d%%\n', ...
                        portName, hs.battery);
                    obj.sendControl(0, 0, 0, 0);       % clear any old inputs
                    pause(0.1);
                case {'drone-not-ready', 'no-drone'}
                    % The controller is there, so keep the link open: the
                    % drone starts answering as soon as it is on and paired.
                    obj.LinkStatus  = hs.verdict;
                    obj.LinkMessage = hs.message;
                    obj.warnPlain('CoDroneEDU:DroneNotReady', hs.message);
                otherwise
                    % Nothing CoDrone-like on this port
                    obj.close();
                    error('CoDroneEDU:NoController', '%s', hs.message);
            end
        end

        function close(obj)
            %CLOSE Disconnect and release the serial port.
            %   Safe to call more than once, and after a failed connect.
            if obj.IsConnected && ~strcmp(obj.LinkStatus, 'closed')
                % Only talk to a port known to be a CoDrone controller
                try
                    obj.sendControl(0,0,0,0);
                catch
                end
                obj.say('Disconnected.\n');
            end
            if ~isempty(obj.sp)
                try flush(obj.sp); catch; end
                try delete(obj.sp); catch; end
            end
            obj.sp = [];
            obj.IsConnected = false;
            obj.LinkStatus  = 'closed';
        end

    end

    % =====================================================================
    %  FLIGHT COMMANDS
    % =====================================================================
    methods

        function takeoff(obj)
            %TAKEOFF Command the drone to take off and hover.
            obj.assertOpen();
            obj.sendFlightEvent(obj.FE_TAKEOFF);
            % Wait until drone reports TakeOff then Flight
            for k = 1:30
                pause(0.15);
                st = obj.getState();
                if st.modeFlight == obj.MF_FLIGHT
                    break
                end
            end
        end

        function land(obj)
            %LAND Command the drone to land.
            obj.assertOpen();
            obj.sendControl(0, 0, 0, 0);
            pause(0.05);
            obj.sendFlightEvent(obj.FE_LANDING);
            % Wait until drone reports Ready
            for k = 1:40
                pause(0.15);
                st = obj.getState();
                if st.modeFlight == obj.MF_READY
                    break
                end
            end
        end

        function emergency_stop(obj)
            %EMERGENCY_STOP Immediately stop all motors.
            obj.assertOpen();
            obj.sendCommandRaw(obj.CMD_STOP, 0);
        end

        function hover(obj, duration)
            %HOVER Hold position for the given duration (seconds).
            %   drone.hover(2)
            arguments
                obj
                duration (1,1) double = 1
            end
            obj.sendControl(0, 0, 0, 0);
            pause(duration);
        end

        function sendControl(obj, roll, pitch, yaw, throttle)
            %SENDCONTROL Send roll/pitch/yaw/throttle values (-100 to 100).
            %   drone.sendControl(0, 50, 0, 0)   % pitch forward at 50%
            arguments
                obj
                roll     (1,1) int8
                pitch    (1,1) int8
                yaw      (1,1) int8
                throttle (1,1) int8
            end
            obj.assertOpen();
            payload = typecast([roll, pitch, yaw, throttle], 'uint8');  % 4 signed bytes
            obj.transferPacket(obj.DT_CONTROL, obj.DEV_DRONE, payload);
        end

        function sendControlDuration(obj, roll, pitch, yaw, throttle, durationSec)
            %SENDCONTROLDURATION Send control values for a fixed duration.
            %   drone.sendControlDuration(0, 30, 0, 0, 2)   % forward 2s
            arguments
                obj
                roll     (1,1) int8
                pitch    (1,1) int8
                yaw      (1,1) int8
                throttle (1,1) int8
                durationSec (1,1) double
            end
            tEnd = tic;
            while toc(tEnd) < durationSec
                obj.sendControl(roll, pitch, yaw, throttle);
                pause(0.1);
            end
            obj.sendControl(0, 0, 0, 0);
        end

        function sendControlPosition(obj, x, y, z, vel, heading, rotVel)
            %SENDCONTROLPOSITION Send a position-mode movement command.
            %   x,y,z in meters (float), vel in m/s (float),
            %   heading in degrees (int16), rotVel in deg/s (int16).
            %
            %   drone.sendControlPosition(1, 0, 0, 0.5, 0, 0)
            arguments
                obj
                x   (1,1) single
                y   (1,1) single
                z   (1,1) single
                vel (1,1) single
                heading  (1,1) int16
                rotVel   (1,1) int16
            end
            obj.assertOpen();
            payload = [ ...
                typecast(single(x),   'uint8'), ...
                typecast(single(y),   'uint8'), ...
                typecast(single(z),   'uint8'), ...
                typecast(single(vel), 'uint8'), ...
                typecast(int16(heading), 'uint8'), ...
                typecast(int16(rotVel),  'uint8')  ...
            ];
            obj.transferPacket(obj.DT_CONTROL, obj.DEV_DRONE, payload);
        end

        function flip(obj, direction)
            %FLIP Perform an aerial flip.
            %   drone.flip('front')
            %   drone.flip('rear')
            %   drone.flip('left')
            %   drone.flip('right')
            arguments
                obj
                direction (1,:) char {mustBeMember(direction, ...
                    {'front','rear','left','right'})}
            end
            switch lower(direction)
                case 'front', fe = obj.FE_FLIP_FRONT;
                case 'rear',  fe = obj.FE_FLIP_REAR;
                case 'left',  fe = obj.FE_FLIP_LEFT;
                case 'right', fe = obj.FE_FLIP_RIGHT;
            end
            obj.sendFlightEvent(fe);
        end

        function reset_heading(obj)
            %RESET_HEADING Reset the yaw reference to current orientation.
            obj.sendFlightEvent(obj.FE_RESET_HEADING);
        end

    end

    % =====================================================================
    %  SENSOR READING
    % =====================================================================
    methods

        function st = getState(obj)
            %GETSTATE Request and return drone state.
            %   st = drone.getState()
            %   st.modeFlight, st.battery, etc.
            obj.assertOpen();
            obj.sendRequest(obj.DEV_DRONE, obj.DT_STATE);
            pause(0.04);
            obj.drainSerial();

            raw = obj.lastState;
            st.modeSystem         = raw(1);
            st.modeFlight         = raw(2);
            st.modeControlFlight  = raw(3);
            st.modeMovement       = raw(4);
            st.headless           = raw(5);
            st.controlSpeed       = raw(6);
            st.sensorOrientation  = raw(7);
            st.battery            = raw(8);
        end

        function pct = get_battery(obj)
            %GET_BATTERY Return battery percentage (0-100).
            st = obj.getState();
            pct = double(st.battery);
        end

        function att = get_attitude(obj)
            %GET_ATTITUDE Return roll, pitch, yaw in degrees.
            %   att = drone.get_attitude()
            %   att.roll, att.pitch, att.yaw  (int16, degrees)
            obj.assertOpen();
            obj.sendRequest(obj.DEV_DRONE, obj.DT_ATTITUDE);
            pause(0.04);
            obj.drainSerial();
            vals = typecast(obj.lastAttitude, 'int16');  % 3 x int16
            att.roll  = double(vals(1));
            att.pitch = double(vals(2));
            att.yaw   = double(vals(3));
        end

        function r = get_range(obj)
            %GET_RANGE Return range-sensor distances.
            %   r = drone.get_range()
            %   r.left, r.front, r.right, r.rear, r.top, r.bottom (int16, mm)
            obj.assertOpen();
            obj.sendRequest(obj.DEV_DRONE, obj.DT_RANGE);
            pause(0.04);
            obj.drainSerial();
            vals = typecast(obj.lastRange, 'int16');  % 6 x int16
            r.left   = double(vals(1));
            r.front  = double(vals(2));
            r.right  = double(vals(3));
            r.rear   = double(vals(4));
            r.top    = double(vals(5));
            r.bottom = double(vals(6));
        end

        function m = get_motion(obj)
            %GET_MOTION Return IMU data (accel, gyro, angle).
            %   m = drone.get_motion()
            %   m.accelX/Y/Z, m.gyroRoll/Pitch/Yaw, m.angleRoll/Pitch/Yaw
            obj.assertOpen();
            obj.sendRequest(obj.DEV_DRONE, obj.DT_MOTION);
            pause(0.04);
            obj.drainSerial();
            vals = typecast(obj.lastMotion, 'int16');  % 9 x int16
            m.accelX     = double(vals(1));
            m.accelY     = double(vals(2));
            m.accelZ     = double(vals(3));
            m.gyroRoll   = double(vals(4));
            m.gyroPitch  = double(vals(5));
            m.gyroYaw    = double(vals(6));
            m.angleRoll  = double(vals(7));
            m.anglePitch = double(vals(8));
            m.angleYaw   = double(vals(9));
        end

        function h = get_height(obj)
            %GET_HEIGHT Return estimated height from bottom range sensor (mm).
            r = obj.get_range();
            h = r.bottom;
        end

        function t = get_trim(obj)
            %GET_TRIM Return current trim values.
            obj.assertOpen();
            obj.sendRequest(obj.DEV_DRONE, obj.DT_TRIM);
            pause(0.04);
            obj.drainSerial();
            vals = typecast(obj.lastTrim, 'int16');  % 4 x int16
            t.roll     = double(vals(1));
            t.pitch    = double(vals(2));
            t.yaw      = double(vals(3));
            t.throttle = double(vals(4));
        end

    end

    % =====================================================================
    %  LED CONTROL
    % =====================================================================
    methods

        function set_drone_LED(obj, r, g, b, brightness)
            %SET_DRONE_LED Set drone body LED colour (hold mode).
            %   drone.set_drone_LED(255, 0, 0, 100)   % red
            %   brightness 0-255 (mapped to interval field)
            arguments
                obj
                r (1,1) uint8
                g (1,1) uint8
                b (1,1) uint8
                brightness (1,1) uint8 = 255
            end
            obj.assertOpen();
            % LightModeColor payload: mode(B) + interval(H) + R G B
            mode = obj.LM_BODY_HOLD;
            interval = uint16(brightness);
            payload = [mode, typecast(interval, 'uint8'), r, g, b];
            obj.transferPacket(obj.DT_LIGHT_MODE, obj.DEV_DRONE, payload);
        end

        function drone_LED_off(obj)
            %DRONE_LED_OFF Turn off drone LEDs.
            obj.set_drone_LED(0, 0, 0, 0);
        end

        function controller_LED(obj, r, g, b, brightness)
            %CONTROLLER_LED Set controller body LED colour.
            arguments
                obj
                r (1,1) uint8
                g (1,1) uint8
                b (1,1) uint8
                brightness (1,1) uint8 = 255
            end
            mode = uint8(0x22);   % LightModeController.BodyHold
            interval = uint16(brightness);
            payload = [mode, typecast(interval, 'uint8'), r, g, b];
            obj.transferPacket(obj.DT_LIGHT_MODE, obj.DEV_CONTROLLER, payload);
        end

    end

    % =====================================================================
    %  BUZZER
    % =====================================================================
    methods

        function play_note(obj, note, durationMs)
            %PLAY_NOTE Play a musical note on the controller buzzer.
            %   note = scale index (0x00=C1 .. 0x2D=A4 .. 0x5F=B8)
            %       or use the helper:  drone.play_note(drone.noteIndex('C4'), 500)
            %   durationMs = duration in milliseconds
            arguments
                obj
                note       (1,1) uint16
                durationMs (1,1) uint16 = 500
            end
            obj.assertOpen();
            buzMode = obj.BZ_SCALE;
            payload = [buzMode, typecast(note, 'uint8'), typecast(durationMs, 'uint8')];
            obj.transferPacket(obj.DT_BUZZER, obj.DEV_CONTROLLER, payload);
        end

        function play_hz(obj, freqHz, durationMs)
            %PLAY_HZ Play a tone at the given frequency (Hz).
            %   drone.play_hz(440, 1000)   % A4 for 1 second
            arguments
                obj
                freqHz     (1,1) uint16
                durationMs (1,1) uint16 = 500
            end
            obj.assertOpen();
            buzMode = obj.BZ_HZ;
            payload = [buzMode, typecast(freqHz, 'uint8'), typecast(durationMs, 'uint8')];
            obj.transferPacket(obj.DT_BUZZER, obj.DEV_CONTROLLER, payload);
        end

        function buzzer_off(obj)
            %BUZZER_OFF Stop buzzer immediately.
            payload = [obj.BZ_STOP, uint8([0 0 0 0])];
            obj.transferPacket(obj.DT_BUZZER, obj.DEV_CONTROLLER, payload);
        end

    end

    % =====================================================================
    %  DISPLAY (controller OLED)
    % =====================================================================
    methods

        function display_clear(obj)
            %DISPLAY_CLEAR Clear the controller's OLED display.
            obj.assertOpen();
            % DisplayClear has no additional options needed
            obj.transferPacket(obj.DT_DISPLAY_CLEAR, obj.DEV_CONTROLLER, uint8([]));
        end

    end

    % =====================================================================
    %  SPEED HELPERS
    % =====================================================================
    methods

        function speed_change(obj, level)
            %SPEED_CHANGE Set speed preset (1=slow, 2=medium, 3=fast).
            arguments
                obj
                level (1,1) {mustBeMember(level,[1,2,3])} = 2
            end
            speeds = [1, 2, 3];   % maps to ControlSpeed values
            obj.sendCommandRaw(obj.CMD_CONTROL_SPEED, speeds(level));
        end

    end

    % =====================================================================
    %  UTILITY HELPERS
    % =====================================================================
    methods (Static)

        function idx = noteIndex(name)
            %NOTEINDEX Convert note name like 'C4', 'A4', 'FS5' to scale index.
            %   idx = CoDroneEDU.noteIndex('A4')   % returns 0x2D = 45
            %
            %   Notes: C CS D DS E F FS G GS A AS B  (S = sharp)
            %   Octave: 1-8
            noteNames = {'C','CS','D','DS','E','F','FS','G','GS','A','AS','B'};
            name = upper(strtrim(name));
            octave = str2double(name(end));
            notePart = name(1:end-1);
            noteNum = find(strcmp(noteNames, notePart), 1) - 1;
            if isempty(noteNum) || isnan(octave) || octave < 1 || octave > 8
                error('CoDroneEDU:BadNote', 'Invalid note: %s', name);
            end
            idx = uint16((octave-1)*12 + noteNum);
        end

        function ports = listPorts()
            %LISTPORTS List available serial ports.
            ports = serialportlist("available");
        end

        function ports = findPorts()
            %FINDPORTS List serial ports and say what each one is.
            %   p = CoDroneEDU.findPorts() returns a struct array, controller
            %   first, with fields:
            %     Name         'COM5', '/dev/ttyACM0', '/dev/cu.usbmodem1101'
            %     Description  'CoDrone controller', 'Bluetooth link',
            %                  'built-in serial port', ... ('' if unknown)
            %     Kind         'usb', 'usb-adapter', 'bluetooth', 'builtin', ''
            %     VID, PID     USB vendor/product IDs as hex text, or ''
            %     IsCoDrone    true when the USB vendor ID is 0483, the chip
            %                  maker of the CoDrone EDU Smart Controller
            %     IsAvailable  true when no program has the port open
            %   USB IDs are read on Windows (registry) and Linux (sysfs). On
            %   macOS the controller shows up as a usbmodem port.
            template = struct('Name','', 'Description','', 'Kind','', ...
                'VID','', 'PID','', 'IsCoDrone',false, 'IsAvailable',false);
            ports = repmat(template, 1, 0);

            allP = serialportlist("all");
            if isempty(allP)
                return
            end
            names = cellstr(allP);
            freeNames = cellstr(serialportlist("available"));

            if ispc
                usbIDs = CoDroneEDU.winUsbSerialIDs();
                kinds  = CoDroneEDU.winPortDrivers();
            end

            for k = 1:numel(names)
                p = template;
                p.Name = names{k};
                if ispc
                    if isKey(kinds, p.Name)
                        p.Kind = kinds(p.Name);
                    end
                    if isKey(usbIDs, p.Name)
                        ids = usbIDs(p.Name);
                        p.VID  = ids(1:4);
                        p.PID  = ids(6:9);
                        p.Kind = 'usb';
                    end
                elseif ismac
                    if contains(p.Name, 'usbmodem')
                        p.Kind = 'usb';
                    elseif contains(lower(p.Name), 'bluetooth')
                        p.Kind = 'bluetooth';
                    end
                else
                    [p.Kind, p.VID, p.PID] = CoDroneEDU.linuxPortInfo(p.Name);
                end
                p.IsCoDrone   = strcmpi(p.VID, CoDroneEDU.CONTROLLER_VID);
                p.IsAvailable = any(strcmp(p.Name, freeNames));
                p.Description = CoDroneEDU.describePort(p);
                ports(end+1) = p; %#ok<AGROW>
            end

            % Controller first, then other USB serial, then everything else.
            % On macOS the /dev/cu.* name is the one to open, so it goes
            % ahead of its /dev/tty.* twin. sort() keeps ties in order.
            rank = 3 * ones(1, numel(ports));
            rank(strcmp({ports.Kind}, 'usb')) = 1;
            rank([ports.IsCoDrone]) = 0;
            rank = rank + 0.5 * startsWith({ports.Name}, '/dev/tty.');
            [~, order] = sort(rank);
            ports = ports(order);
        end

        function hs = probe(portName)
            %PROBE Open a port briefly and report what answers on it.
            %   hs = CoDroneEDU.probe('COM5') opens the port, asks the
            %   controller and the drone to identify themselves, closes the
            %   port again and returns counts of what came back plus a
            %   verdict and a plain-language message. Nothing flies.
            %   CoDroneDiagnose uses this.
            d = CoDroneEDU();
            d.quiet = true;
            cleaner = onCleanup(@() d.close()); %#ok<NASGU>
            d.openPort(char(portName));
            hs = d.handshake();
        end

    end

    % =====================================================================
    %  PORT AND REPORT HELPERS (PRIVATE)
    % =====================================================================
    methods (Static, Access = private)

        function d = describePort(p)
            switch p.Kind
                case 'usb'
                    if p.IsCoDrone
                        d = 'CoDrone controller';
                    elseif ~isempty(p.VID)
                        d = sprintf('USB serial device (VID %s)', p.VID);
                    else
                        d = 'USB serial device';
                    end
                case 'usb-adapter'
                    d = 'USB-serial adapter';
                case 'bluetooth'
                    d = 'Bluetooth link';
                case 'builtin'
                    d = 'built-in serial port';
                otherwise
                    d = '';
            end
        end

        function ids = winUsbSerialIDs()
            % COM name -> 'VVVV:PPPP' for every device Windows runs through
            % its USB serial driver (usbser), which is what the Smart
            % Controller uses. Read from the registry; empty if unreadable.
            ids  = containers.Map('KeyType','char', 'ValueType','char');
            hklm = 'HKEY_LOCAL_MACHINE';
            base = 'SYSTEM\CurrentControlSet\Services\usbser\Enum';
            try
                n = double(winqueryreg(hklm, base, 'Count'));
            catch
                return
            end
            for k = 0:n-1
                try
                    inst = winqueryreg(hklm, base, sprintf('%d', k));
                    com  = winqueryreg(hklm, ...
                        ['SYSTEM\CurrentControlSet\Enum\' inst '\Device Parameters'], ...
                        'PortName');
                    tok = regexp(inst, 'VID_([0-9A-Fa-f]{4})&PID_([0-9A-Fa-f]{4})', ...
                        'tokens', 'once');
                    if ~isempty(tok)
                        ids(com) = upper([tok{1} ':' tok{2}]);
                    end
                catch
                end
            end
        end

        function kinds = winPortDrivers()
            % COM name -> rough kind, from HARDWARE\DEVICEMAP\SERIALCOMM,
            % which pairs each COM name with its driver's device name
            % (\Device\USBSER000, \Device\BthModem0, \Device\Serial0, ...)
            kinds = containers.Map('KeyType','char', 'ValueType','char');
            hklm = 'HKEY_LOCAL_MACHINE';
            key  = 'HARDWARE\DEVICEMAP\SERIALCOMM';
            try
                devs = winqueryreg('name', hklm, key);
            catch
                return
            end
            for k = 1:numel(devs)
                try
                    com = winqueryreg(hklm, key, devs{k});
                    d = lower(devs{k});
                    if contains(d, {'usbser', 'usbcdc', 'stmcdc'})
                        kinds(com) = 'usb';
                    elseif contains(d, 'bth')
                        kinds(com) = 'bluetooth';
                    elseif contains(d, {'vcp', 'silabser', 'ch34', 'prolific', ...
                                        'ser2pl', 'cp210', 'ftdi'})
                        kinds(com) = 'usb-adapter';
                    elseif ~isempty(regexp(d, '\\serial\d+$', 'once'))
                        kinds(com) = 'builtin';
                    end
                catch
                end
            end
        end

        function [kind, vid, pid] = linuxPortInfo(portName)
            kind = ''; vid = ''; pid = '';
            [~, base] = fileparts(portName);              % e.g. 'ttyACM0'
            if startsWith(base, 'ttyACM')
                kind = 'usb';
            elseif startsWith(base, 'ttyUSB')
                kind = 'usb-adapter';
            elseif startsWith(base, 'ttyS')
                kind = 'builtin';
            elseif startsWith(base, 'rfcomm')
                kind = 'bluetooth';
            end
            if strcmp(kind, 'usb')
                try
                    devDir = ['/sys/class/tty/' base '/device/../'];
                    vid = upper(strtrim(fileread([devDir 'idVendor'])));
                    pid = upper(strtrim(fileread([devDir 'idProduct'])));
                catch
                    vid = ''; pid = '';
                end
            end
        end

        function name = flightModeName(v)
            switch double(v)
                case 0,   name = 'None';
                case 16,  name = 'Ready';
                case 17,  name = 'Start';
                case 18,  name = 'TakeOff';
                case 19,  name = 'Flight';
                case 20,  name = 'Landing';
                case 21,  name = 'Flip';
                case 22,  name = 'Reverse';
                case 32,  name = 'Stop';
                case 48,  name = 'Accident';
                case 49,  name = 'Error';
                case 64,  name = 'Test';
                otherwise
                    name = sprintf('0x%02X', double(v));
            end
        end

        function tf = isJrotc(model)
            % JROTC-edition hardware uses project number 0x000C
            tf = model ~= 0 && bitshift(uint32(model), -16) == uint32(12);
        end

    end

    % =====================================================================
    %  LOW-LEVEL PROTOCOL (PRIVATE)
    % =====================================================================
    methods (Access = private)

        % --- Find the controller's port, the way Robolink's library does:
        %     by the USB vendor ID of its chip (0483, STMicroelectronics) ---
        function port = detectController(obj)
            ports = CoDroneEDU.findPorts();
            if isempty(ports)
                error('CoDroneEDU:NotFound', ['No serial ports found. Check that ' ...
                    'the controller is switched on and the USB cable carries data.']);
            end
            free = [ports.IsAvailable];
            pick = find([ports.IsCoDrone] & free, 1);
            if isempty(pick) && nnz(free) == 1
                pick = find(free, 1);            % only one choice
            end
            if isempty(pick)
                pick = find(strcmp({ports.Kind}, 'usb') & free, 1);
            end
            if isempty(pick)
                if any([ports.IsCoDrone])
                    msg = sprintf(['The controller (%s) is open in another program. ' ...
                        'Close Blockly, Python or other CoDroneApp windows.'], ...
                        ports(find([ports.IsCoDrone], 1)).Name);
                else
                    msg = ['Could not tell which port is the controller. Ports: ' ...
                        strjoin({ports.Name}, ', ') '. Call connect(''COMx'') with one of them.'];
                end
                error('CoDroneEDU:NotFound', '%s', msg);
            end
            port = ports(pick).Name;
            if isempty(ports(pick).Description)
                obj.say('Using %s\n', port);
            else
                obj.say('Using %s (%s)\n', port, ports(pick).Description);
            end
        end

        % --- Open the port the way pyserial does in Robolink's library ---
        function openPort(obj, portName)
            obj.PortName = portName;
            obj.say('Opening %s at 57600 baud...\n', portName);
            try
                obj.sp = serialport(portName, 57600);
            catch ex
                error('CoDroneEDU:PortBusy', ...
                    'Could not open %s. It may be open in another program. MATLAB said: %s', ...
                    portName, ex.message);
            end
            try
                obj.sp.Timeout = 2;
                % pyserial raises DTR and RTS when it opens a port. Some USB
                % serial setups only pass data once DTR is up, so match it.
                try setDTR(obj.sp, true); catch; end
                try setRTS(obj.sp, true); catch; end
                flush(obj.sp);
            catch ex
                obj.close();
                rethrow(ex);
            end
            obj.rxBuf = uint8([]);
            obj.IsConnected = true;
        end

        % --- Ask the controller, then the drone, to answer. Count what
        %     comes back so a failure can be pinned on the right part. ---
        function hs = handshake(obj)
            obj.rxStats = struct('bytes',0, 'frames',0, 'crcErrors',0, ...
                'fromDrone',0, 'fromController',0, 'stateFrames',0);
            obj.lastState       = zeros(1,8,'uint8');
            obj.ControllerModel = 0;
            obj.DroneModel      = 0;
            linkSent = false;
            obj.say('Checking for the controller and drone...\n');

            % 1. Is a CoDrone controller on this port?
            for k = 1:3
                obj.sendRequest(obj.DEV_CONTROLLER, obj.DT_INFORMATION);
                pause(0.05);
                obj.drainSerial();
                if obj.rxStats.fromController > 0
                    break
                end
            end

            % 2. Does the drone answer, and is it Ready? (same test as
            %    Robolink's library)
            ready = obj.pollDroneReady(15);

            % 3. The controller answers but the drone is silent. The
            %    controller may be in flight mode instead of LINK, in which
            %    case it does not relay. Robolink's browser library forces
            %    LINK on every connect; do it here only when needed.
            if ~ready && obj.rxStats.fromController > 0 && obj.rxStats.stateFrames == 0
                obj.transferPacket(obj.DT_COMMAND, obj.DEV_CONTROLLER, ...
                    uint8([obj.CMD_MODE_CONTROLLER, obj.MODE_CTRL_LINK]));
                linkSent = true;
                pause(0.3);
                ready = obj.pollDroneReady(10);
            end

            % 4. Drone model, for reports (also tells JROTC kits apart)
            if obj.rxStats.stateFrames > 0
                obj.sendRequest(obj.DEV_DRONE, obj.DT_INFORMATION);
                pause(0.05);
                obj.drainSerial();
            end

            hs = obj.rxStats;
            hs.port            = obj.PortName;
            hs.linkModeSent    = linkSent;
            hs.modeFlight      = double(obj.lastState(2));
            hs.modeFlightName  = CoDroneEDU.flightModeName(obj.lastState(2));
            hs.battery         = double(obj.lastState(8));
            hs.controllerModel = obj.ControllerModel;
            hs.droneModel      = obj.DroneModel;
            [hs.verdict, hs.message] = obj.verdictFor(hs, ready);
        end

        function [verdict, msg] = verdictFor(obj, hs, ready)
            port = obj.PortName;
            if ready
                verdict = 'ready';
                msg = sprintf('The drone answered on %s and is ready. Battery %d%%.', ...
                    port, hs.battery);
            elseif hs.stateFrames > 0
                verdict = 'drone-not-ready';
                msg = sprintf(['The drone answered on %s but reports "%s" instead of ' ...
                    'Ready. Set it flat on the floor; if that does not clear it, ' ...
                    'turn the drone off and on.'], port, hs.modeFlightName);
            elseif hs.fromController > 0 || hs.frames > 0
                verdict = 'no-drone';
                msg = sprintf(['The controller on %s answers, but the drone does not. ' ...
                    'Turn the drone on, check its battery, and pair it with this ' ...
                    'controller.'], port);
                if CoDroneEDU.isJrotc(hs.controllerModel)
                    msg = [msg ' This is a JROTC-edition controller; it only pairs ' ...
                        'with JROTC-edition drones.'];
                end
            else
                verdict = 'no-controller';
                ports = CoDroneEDU.findPorts();
                me    = ports(strcmp({ports.Name}, port));
                other = ports([ports.IsCoDrone] & ~strcmp({ports.Name}, port));
                if hs.bytes > 0
                    what = sprintf(['%s sends data, but not CoDrone packets, so it is ' ...
                        'some other device.'], port);
                elseif ~isempty(me) && me.IsCoDrone
                    what = sprintf(['%s is the CoDrone controller''s port, but the ' ...
                        'controller sent nothing back. Unplug it, switch it off and on, ' ...
                        'plug it back in and connect again.'], port);
                elseif ~isempty(me) && ~isempty(me.Description)
                    what = sprintf('Nothing answered on %s (%s).', port, me.Description);
                else
                    what = sprintf('Nothing answered on %s.', port);
                end
                if ~isempty(other)
                    msg = sprintf('%s The CoDrone controller is on %s; pick that port.', ...
                        what, other(1).Name);
                elseif ~isempty(me) && me.IsCoDrone
                    msg = what;
                else
                    msg = [what ' It is probably not the controller''s port. Pick ' ...
                        'another port, or run CoDroneDiagnose.'];
                end
            end
        end

        function ready = pollDroneReady(obj, tries)
            ready = false;
            for k = 1:tries
                obj.sendRequest(obj.DEV_DRONE, obj.DT_STATE);
                pause(0.04);
                obj.drainSerial();
                if obj.rxStats.stateFrames > 0 && obj.lastState(2) == obj.MF_READY
                    ready = true;
                    return
                end
                pause(0.15);
            end
        end

        % --- Console output that probe() can silence ---
        function say(obj, fmt, varargin)
            if ~obj.quiet
                fprintf(fmt, varargin{:});
            end
        end

        % --- Warning without the long stack trace ---
        function warnPlain(obj, id, msg)
            if obj.quiet
                return
            end
            s = warning('off', 'backtrace');
            warning(id, '%s', msg);
            warning(s);
        end

        % --- Assert serial is open ---
        function assertOpen(obj)
            if ~obj.IsConnected
                error('CoDroneEDU:NotConnected', ...
                    'Not connected. Call drone.connect() first.');
            end
        end

        % --- CRC16 CCITT calculation ---
        function crc = calcCRC16(obj, data)
            crc = uint16(0);
            for k = 1:numel(data)
                idx = bitand(bitxor(bitshift(crc, -8), uint16(data(k))), uint16(255)) + 1;
                crc = bitand(bitxor(bitshift(crc, 8), obj.CRC_TABLE(idx)), uint16(65535));
            end
        end

        % --- Build and transmit a packet ---
        function transferPacket(obj, dataType, toDevice, payload)
            header = uint8([dataType, numel(payload), obj.DEV_BASE, toDevice]);
            crcData = [header, payload];
            crc = obj.calcCRC16(crcData);
            packet = [obj.START_BYTE_1, obj.START_BYTE_2, header, payload, ...
                      typecast(crc, 'uint8')];
            write(obj.sp, packet, 'uint8');
            if obj.Verbose
                fprintf('TX: %s\n', sprintf('%02X ', packet));
            end
        end

        % --- Send a DataType.Request packet ---
        function sendRequest(obj, deviceType, requestedDataType)
            payload = uint8(requestedDataType);
            obj.transferPacket(obj.DT_REQUEST, deviceType, payload);
        end

        % --- Send a DataType.Command packet ---
        function sendCommandRaw(obj, commandType, option)
            payload = uint8([commandType, option]);
            obj.transferPacket(obj.DT_COMMAND, obj.DEV_DRONE, payload);
        end

        % --- Send a FlightEvent ---
        function sendFlightEvent(obj, flightEvent)
            obj.sendCommandRaw(obj.CMD_FLIGHT_EVENT, flightEvent);
        end

        % --- Drain serial buffer and parse all waiting packets ---
        function drainSerial(obj)
            n = obj.sp.NumBytesAvailable;
            if n > 0
                raw = read(obj.sp, n, 'uint8');
                obj.rxBuf = [obj.rxBuf, uint8(raw(:)')];
                obj.rxStats.bytes = obj.rxStats.bytes + n;
            end
            obj.parseBuffer();
        end

        % --- State-machine packet parser ---
        function parseBuffer(obj)
            buf = obj.rxBuf;
            pos = 1;
            bufLen = numel(buf);

            while pos <= bufLen - 1
                % Find start marker 0x0A 0x55
                if buf(pos) ~= 0x0A
                    pos = pos + 1;
                    continue
                end
                if pos + 1 > bufLen || buf(pos + 1) ~= 0x55
                    pos = pos + 1;
                    continue
                end

                % Need at least 2 (start) + 4 (header) = 6 to read pLen
                if pos + 5 > bufLen
                    break   % incomplete, wait for more data
                end

                % MATLAB 1-based layout from pos:
                %   pos   = 0x0A
                %   pos+1 = 0x55
                %   pos+2 = DataType
                %   pos+3 = PayloadLength
                %   pos+4 = FromDevice
                %   pos+5 = ToDevice
                %   pos+6 .. pos+5+pLen = Payload (pLen bytes)
                %   pos+6+pLen          = CRC low byte
                %   pos+7+pLen          = CRC high byte

                hdrStart = pos + 2;
                dt   = buf(hdrStart);
                pLen = double(buf(hdrStart + 1));

                % Real payloads are at most 128 bytes (same rule as
                % Robolink's receiver). Anything longer means this 0x0A 0x55
                % was a coincidence inside other data, so move on.
                if pLen > 128
                    pos = pos + 1;
                    continue
                end

                % Total packet length = 2 + 4 + pLen + 2
                packetEnd = pos + 7 + pLen;   % index of last byte (CRC high)
                if packetEnd > bufLen
                    break   % incomplete packet, wait for more data
                end

                % Header + payload for CRC calculation (4 + pLen bytes)
                hdrPayload = buf(hdrStart : hdrStart + 3 + pLen);

                % CRC16 received (little-endian)
                crcLo = uint16(buf(pos + 6 + pLen));
                crcHi = uint16(buf(pos + 7 + pLen));
                crcRecv = crcLo + bitshift(crcHi, 8);

                crcCalc = obj.calcCRC16(hdrPayload);

                if crcCalc == crcRecv
                    % Valid packet — count it and dispatch
                    fromDev = buf(hdrStart + 2);
                    obj.rxStats.frames = obj.rxStats.frames + 1;
                    if fromDev == obj.DEV_DRONE
                        obj.rxStats.fromDrone = obj.rxStats.fromDrone + 1;
                    elseif fromDev == obj.DEV_CONTROLLER
                        obj.rxStats.fromController = obj.rxStats.fromController + 1;
                    end
                    if dt == obj.DT_STATE
                        obj.rxStats.stateFrames = obj.rxStats.stateFrames + 1;
                    end
                    if pLen > 0
                        payloadData = buf(hdrStart + 4 : hdrStart + 3 + pLen);
                    else
                        payloadData = uint8([]);
                    end
                    obj.handlePacket(dt, fromDev, payloadData);
                    pos = packetEnd + 1;
                else
                    obj.rxStats.crcErrors = obj.rxStats.crcErrors + 1;
                    if obj.Verbose
                        fprintf('CRC mismatch: got %04X calc %04X (dt=0x%02X len=%d)\n', ...
                            crcRecv, crcCalc, dt, pLen);
                    end
                    % Step past this start marker only. Skipping the whole
                    % claimed length could swallow a real packet behind it.
                    pos = pos + 1;
                end
            end

            % Keep unprocessed bytes
            if pos <= bufLen
                obj.rxBuf = buf(pos:end);
            else
                obj.rxBuf = uint8([]);
            end
        end

        % --- Dispatch a parsed packet to storage ---
        function handlePacket(obj, dataType, fromDev, payload)
            if obj.Verbose
                fprintf('RX dataType=0x%02X  from=0x%02X  len=%d\n', ...
                    dataType, fromDev, numel(payload));
            end
            switch dataType
                case obj.DT_INFORMATION
                    % modeUpdate(1) modelNumber(4) version(4) year(2) month day
                    if numel(payload) >= 5
                        model = typecast(payload(2:5), 'uint32');
                        if fromDev == obj.DEV_CONTROLLER
                            obj.ControllerModel = model;
                        elseif fromDev == obj.DEV_DRONE
                            obj.DroneModel = model;
                        end
                    end
                case obj.DT_STATE
                    if numel(payload) >= 8
                        obj.lastState = payload(1:8);
                    end
                case obj.DT_ATTITUDE
                    if numel(payload) >= 6
                        obj.lastAttitude = payload(1:6);
                    end
                case obj.DT_RANGE
                    if numel(payload) >= 12
                        obj.lastRange = payload(1:12);
                    end
                case obj.DT_MOTION
                    if numel(payload) >= 18
                        obj.lastMotion = payload(1:18);
                    end
                case obj.DT_TRIM
                    if numel(payload) >= 8
                        obj.lastTrim = payload(1:8);
                    end
                case obj.DT_ALTITUDE
                    obj.lastAltitude = payload;
                case obj.DT_FLOW
                    obj.lastFlow = payload;
                case obj.DT_ACK
                    % acknowledged; no action needed
                otherwise
                    % store or ignore
            end
        end

    end

end
