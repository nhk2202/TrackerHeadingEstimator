classdef YawEst
    properties (Access = private)
        yaw = 0
        gyroZBias = 0
        P = eye(2)
        last_time = 0
        isUsingGyro = false
        isUsingMag = false
        isUsingGNSS = false
    end

    properties (Constant)
        A = [0, -1; 0, 0]
        B = [1; 0]
        H = [1, 0]
        Q = [0.05, 0; 0, 0]
        Qu = (deg2rad(200)/3600/3)^2
        Rmag = 1e5*(deg2rad(3)/3)^2
        Rgnss = (deg2rad(0.5)/3)^2
        YAW_RATE_MAX = deg2rad(300)
        MAG_NORM_MAX = 1.05
        MAG_NORM_MIN = 0.95
        INNOV_THRESHOLD = 3
    end

    methods
        function self = pushData(self, time, gyroZ, magX, magY, gnssHead,...
                isNewGNSS, isGoodGNSS)
            Ts = time - self.last_time;
            self.last_time = time;
            self.isUsingGyro = false;
            if self.isLegitGyro(gyroZ)
                self.yaw = self.yaw + Ts*(gyroZ - self.gyroZBias);
                self.yaw = clampAngle(self.yaw);
                self.isUsingGyro = true;
            end
            Ad = eye(2) + self.A*Ts + self.A^2*Ts^2/2;
            self.P = Ad*self.P*Ad.' + (self.B*self.Qu*self.B.' + self.Q)*Ts^2;

            self.isUsingMag = false;
            self.isUsingGNSS = false;

            if self.isLegitMag(magX, magY)
                magPsi = -atan2(magY, magX);
                magPsi = clampAngle(magPsi);

                self = self.doUpdate(magPsi, self.Rmag);
                self.isUsingMag = true;
            end

            if isNewGNSS && isGoodGNSS && self.isLegitGNSS(gnssHead)
                self = self.doUpdate(gnssHead, self.Rgnss);
                self.isUsingGNSS = true;
            end
        end

        function [yaw, gyroZBias, isUsingGyro, isUsingMag, isUsingGNSS]...
                = getEst(self)
            yaw = self.yaw;
            gyroZBias = self.gyroZBias;
            isUsingGyro = self.isUsingGyro;
            isUsingMag = self.isUsingMag;
            isUsingGNSS = self.isUsingGNSS;
        end
    end

    methods (Access = private)
        function isLegit = isLegitGyro(self, gyroZ)
            if abs(gyroZ) <= self.YAW_RATE_MAX
                isLegit = true;
            else
                isLegit = false;
            end
        end

        function isLegit = isLegitMag(self, magX, magY)
            magNorm = sqrt(magX^2 + magY^2);
            if magNorm < self.MAG_NORM_MIN || magNorm > self.MAG_NORM_MAX
                isLegit = false;
            else
                magPsi = -atan2(magY, magX);
                magPsi = clampAngle(magPsi);

                S = self.Rmag + self.P(1, 1);
                if sqrt((self.yaw - magPsi)^2/S) > self.INNOV_THRESHOLD
                    isLegit = false;
                else
                    isLegit = true;
                end
            end
        end

        function isLegit = isLegitGNSS(self, gnssHead)
            S = self.Rgnss + self.P(1, 1);
            if sqrt((self.yaw - gnssHead)^2/S) > self.INNOV_THRESHOLD
                isLegit = false;
            else
                isLegit = true;
            end
        end

        function self = doUpdate(self, measurement, cov)
            K = self.P*self.H.'/(cov + self.P(1, 1));
            tmp = [self.yaw; self.gyroZBias] + K*(measurement - self.yaw);
            self.yaw = clampAngle(tmp(1));
            self.gyroZBias = tmp(2);
            self.P = (eye(2) - K*self.H)*self.P*(eye(2) - K*self.H).'...
                + K*cov*K.';
        end
    end
end

function angle = clampAngle(angle)
    while angle < 0
        angle = angle + 2*pi;
    end
    
    while angle > 2*pi
        angle = angle - 2*pi;
    end
end
