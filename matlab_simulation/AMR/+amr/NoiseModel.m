classdef NoiseModel < handle
    % Independent local streams leave the user's global RNG state untouched.
    properties (SetAccess = private)
        Config
        MotionStream
        GyroStream
        WheelStream
        RangeStream
        LinearDisturbance = 0
        AngularDisturbance = 0
    end
    methods
        function obj = NoiseModel(cfg)
            obj.Config = cfg;
            obj.MotionStream = RandStream('mt19937ar','Seed',cfg.seed);
            obj.GyroStream = RandStream('mt19937ar','Seed',cfg.seed+1);
            obj.WheelStream = RandStream('mt19937ar','Seed',cfg.seed+2);
            obj.RangeStream = RandStream('mt19937ar','Seed',cfg.seed+3);
        end

        function [vMeasured, gyroMeasured, rangeMeasured] = measure(obj, v, gyro, range)
            vMeasured = v; gyroMeasured = gyro; rangeMeasured = range;
            if ~obj.Config.noiseEnabled, return; end
            n = obj.Config.noise;
            vMeasured = v + n.wheelSpeedStd*randn(obj.WheelStream);
            gyroMeasured = gyro + n.gyroStd*randn(obj.GyroStream);
            sensor = obj.Config.sensor;
            if isfinite(range) && range >= sensor.minimum && range <= sensor.maximum
                rangeMeasured = range + n.ultrasonicStd*randn(obj.RangeStream);
                rangeMeasured = max(sensor.minimum,min(sensor.maximum,rangeMeasured));
            end
        end

        function [vApplied, wApplied] = command(obj, v, w)
            vApplied = v; wApplied = w;
            if ~obj.Config.noiseEnabled, return; end
            if v == 0 && w == 0
                obj.LinearDisturbance = 0;
                obj.AngularDisturbance = 0;
                return;
            end
            n = obj.Config.noise;
            alpha = exp(-obj.Config.dt/n.correlationTime);
            scale = sqrt(1-alpha^2);
            obj.LinearDisturbance = alpha*obj.LinearDisturbance ...
                + scale*n.motionLinearStd*randn(obj.MotionStream);
            obj.AngularDisturbance = alpha*obj.AngularDisturbance ...
                + scale*n.motionAngularStd*randn(obj.MotionStream);
            dv = max(-3*n.motionLinearStd,min(3*n.motionLinearStd,obj.LinearDisturbance));
            dw = max(-3*n.motionAngularStd,min(3*n.motionAngularStd,obj.AngularDisturbance));
            if v ~= 0
                dv = max(-0.5*abs(v),min(0.5*abs(v),dv));
                vApplied = v + dv;
            end
            wApplied = w + dw;
        end
    end
end
