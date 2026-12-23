// Blocs Nezha V2 (moteurs) intégrés à RobotixCAL-PlanetX.
// Source : https://github.com/elecfreaks/pxt-nezha2 v1.2.6 (ELECFREAKS Co.,Ltd., licence MIT)
// Traduction française : RobotixCAL (voir _locales/fr)

/**
 * Motor blocks for the ELECFREAKS Nezha V2 board
 */

//% color=#ff0011  icon="\uf06d" block="nezhaV2" blockId="nezhaV2"
namespace nezhaV2 {

    export enum MovementDirection {
        //%block="clockwise"
        CW = 1,
        //%block="counterclockwise"
        CCW = 2
    }
    export enum ServoMotionMode {
        //%block="clockwise"
        CW = 2,
        //%block="counterclockwise"
        CCW = 3,
        //%block="shortest path"
        ShortPath = 1
    }
    
    export enum DelayMode {
        //%block="automatic delay"
        AutoDelayStatus = 1,
        //%block="no delay"
        NoDelay = 0
    }
    export enum SportsMode {
        //%block="degrees"
        Degree = 2,
        //%block="turns"
        Circle = 1,
        //%block="seconds"
        Second = 3
    }
    
    
    export enum VerticallDirection {
        //%block="forward"
        Up = 1,
        //%block="backward"
        Down = 2
    }
    
    export enum Uint {
        //%block="cm"
        cm = 1,
        //%block="inch"
        inch = 2
    }
    
    export enum DistanceAndAngleUnit {
        //%block="degrees"
        Degree = 2,
        //%block="turns"
        Circle = 1,
        //%block="seconds"
        Second = 3,
        //%block="cm"
        cm = 4,
        //%block="inch"
        inch = 5
    }
    
    export enum TurnSide {
        //%block="left"
        Left = 1,
        //%block="right"
        Right = 2
    }

    export enum MotorPostion {
        //%block="M1"
        M1 = 1,
        //%block="M2"
        M2 = 2,
        //%block="M3"
        M3 = 3,
        //%block="M4"
        M4 = 4
    }

    let i2cAddr: number = 0x10;
    let servoSpeedGlobal = 900
    // 相对角度值(用于相对角度值归零函数)
    let relativeAngularArr = [0, 0, 0, 0];
    // 组合积木块变量
    let motorLeftGlobal = 0
    let motorRightGlobal = 0
    let degreeToDistance = 0
    let wheelBaseDistance = 0
    let comboRotateCalibrationFactor = 1.0

    // --- Asservissement en ligne droite et compensation de trajectoire (ajout RobotixCAL) ---
    // Les deux roues sont comparées par leurs encodeurs et la roue en avance est ralentie.
    // Réglages volontairement doux : les moteurs Nezha V2 sont déjà bien synchronisés par
    // la carte, et une correction trop vive ou trop fréquente fait zigzaguer le robot.
    const STRAIGHT_KP = 0.3          // % de vitesse retiré par degré d'écart (au-delà de la zone morte)
    const STRAIGHT_DEADBAND = 1.5    // écart toléré sans corriger (degrés)
    const STRAIGHT_MAX_CORR = 10     // correction maximale (% de vitesse)
    const STRAIGHT_HOLD_MS = 120     // durée minimale entre deux retouches de 1 % sur une roue
    const STRAIGHT_MIN_SPEED = 15    // vitesse d'approche finale (%)
    const STRAIGHT_DECEL = 0.25      // freinage : % de vitesse par degré restant
    const STRAIGHT_STALL_MS = 2000   // arrêt de sécurité si le robot n'avance plus
    const STRAIGHT_PERIOD_MS = 40    // pause entre deux mesures
    let straightEnabled = false
    let straightGain = 1
    // Compensation de trajectoire : > 0 fait tourner la roue droite un peu plus (corrige vers
    // la gauche), < 0 la roue gauche un peu plus (corrige vers la droite). 0.01 = 1 %.
    let straightTrim = 0
    // Numéro du mouvement asservi en cours ; tout autre bloc moteur l'augmente,
    // ce qui met fin à la boucle de correction.
    let straightRunId = 0

    function cancelStraight(): void {
        straightRunId += 1
    }

    function straightUsable(): boolean {
        return (straightEnabled || straightTrim != 0) && motorLeftGlobal != 0
            && motorRightGlobal != 0 && motorLeftGlobal != motorRightGlobal
    }

    function straightLoop(myId: number, speed: number, direction: VerticallDirection, targetDeg: number, timeMs: number): void {
        const motorL = motorLeftGlobal
        const motorR = motorRightGlobal
        // Même convention que comboRun : la roue gauche est montée en miroir.
        const dirL = direction == VerticallDirection.Up ? MovementDirection.CCW : MovementDirection.CW
        const dirR = direction == VerticallDirection.Up ? MovementDirection.CW : MovementDirection.CCW
        if (speed > 100) {
            speed = 100
        }
        // Rapport voulu entre les deux roues (1 et 1 sans compensation de trajectoire).
        const ratioL = 1 + Math.max(straightTrim, 0)    // la gauche doit parcourir ratioL fois moins
        const ratioR = 1 + Math.max(-straightTrim, 0)
        const startL = readAngle(motorL)
        const startR = readAngle(motorR)
        const t0 = input.runningTime()
        let sentL = -1
        let sentR = -1
        let changeL = 0
        let changeR = 0
        let bestProgress = 0
        let progressTime = t0

        while (myId == straightRunId) {
            // Chemin parcouru par chaque roue depuis le départ, en degrés.
            const dL = Math.abs(readAngle(motorL) - startL) * 0.1
            const dR = Math.abs(readAngle(motorR) - startR) * 0.1
            const now = input.runningTime()
            const progress = (dL + dR) / 2

            if (targetDeg > 0 && progress >= targetDeg) {
                break
            }
            if (timeMs > 0 && now - t0 >= timeMs) {
                break
            }
            if (progress > bestProgress + 1) {
                bestProgress = progress
                progressTime = now
            } else if (now - progressTime > STRAIGHT_STALL_MS) {
                break   // robot bloqué ou encodeur muet
            }

            // Vitesse visée : pleine vitesse, puis freinage avant la cible.
            let v = speed
            if (targetDeg > 0) {
                v = Math.min(v, STRAIGHT_MIN_SPEED + (targetDeg - progress) * STRAIGHT_DECEL)
            }

            // Écart entre les roues (positif : la gauche est en avance), zone morte comprise.
            let err = dL * ratioL - dR * ratioR
            if (err > STRAIGHT_DEADBAND) {
                err -= STRAIGHT_DEADBAND
            } else if (err < -STRAIGHT_DEADBAND) {
                err += STRAIGHT_DEADBAND
            } else {
                err = 0
            }
            let correction = straightEnabled ? straightGain * STRAIGHT_KP * err : STRAIGHT_KP * err
            correction = Math.max(-STRAIGHT_MAX_CORR, Math.min(STRAIGHT_MAX_CORR, correction))

            // On ralentit seulement la roue en avance ; la carte n'accepte que des vitesses entières.
            const cmdL = Math.max(0, Math.min(100, Math.round(v / ratioL - Math.max(correction, 0))))
            const cmdR = Math.max(0, Math.min(100, Math.round(v / ratioR + Math.min(correction, 0))))
            // Les petites retouches (1 %) sont espacées pour ne pas secouer les moteurs ;
            // les vrais changements de vitesse (freinage) passent tout de suite.
            if (cmdL != sentL && (Math.abs(cmdL - sentL) > 1 || now - changeL >= STRAIGHT_HOLD_MS)) {
                __start(motorL, dirL, cmdL)
                sentL = cmdL
                changeL = now
            }
            if (cmdR != sentR && (Math.abs(cmdR - sentR) > 1 || now - changeR >= STRAIGHT_HOLD_MS)) {
                __start(motorR, dirR, cmdR)
                sentR = cmdR
                changeR = now
            }
            basic.pause(STRAIGHT_PERIOD_MS)
        }

        // Si un autre bloc a pris la main entre-temps, on ne touche plus aux moteurs.
        if (myId == straightRunId) {
            __stop(motorL)
            __stop(motorR)
        }
    }

    export function delayMs(ms: number): void {
        let time = input.runningTime() + ms
        while (time >= input.runningTime()) {

        }
    }

    export function motorDelay(value: number, motorFunction: SportsMode) {
        let delayTime = 0;
        if (value == 0 || servoSpeedGlobal == 0) {
            return;
        } else if (motorFunction == SportsMode.Circle) {
            delayTime = value * 360000.0 / servoSpeedGlobal + 500;
        } else if (motorFunction == SportsMode.Second) {
            delayTime = (value * 1000);
        } else if (motorFunction == SportsMode.Degree) {
            delayTime = value * 1000.0 / servoSpeedGlobal + 500;
        }
        basic.pause(delayTime);

    }

    /**
     * Run a motor at a given speed and direction for a number of turns, degrees or seconds.
     * @param motor the motor port, eg: M1
     * @param speed speed in percent, eg: 50
     * @param direction direction of rotation
     * @param value amount to run, eg: 1
     * @param mode unit of the amount (turns, degrees or seconds)
     * @param isDelay wait for the movement to finish before continuing
     */
    //% group="Basic functions"
    //% block="set %motor at %speed\\%to run %direction %value %mode || %isDelay"
    //% inlineInputMode=inline
    //% speed.min=0  speed.max=100
    //% weight=407 
    export function move(motor: MotorPostion, speed: number, direction: MovementDirection, value: number, mode: SportsMode, isDelay: DelayMode = DelayMode.AutoDelayStatus): void {
        if (speed <= 0 || value <= 0) {
            // 速度和运行值不能小于等于0
            return;
        }
        cancelStraight();
        setServoSpeed(speed);
        __move(motor, direction, value, mode);
        if (isDelay) {
            motorDelay(value, mode);
        }
    }

    export function __move(motor: MotorPostion, direction: MovementDirection, value: number, mode: SportsMode): void {

        let buf = pins.createBuffer(8);
        buf[0] = 0xFF;
        buf[1] = 0xF9;
        buf[2] = motor;
        buf[3] = direction;
        buf[4] = 0x70;
        buf[5] = (value >> 8) & 0XFF;
        buf[6] = mode;
        buf[7] = (value >> 0) & 0XFF;
        pins.i2cWriteBuffer(i2cAddr, buf);

    }

    /**
     * Turn a motor to an absolute angle (0-359 degrees).
     * @param motor the motor port, eg: M1
     * @param turnMode direction used to reach the angle
     * @param angle target angle in degrees, eg: 90
     * @param isDelay wait for the movement to finish before continuing
     */
    //% group="Basic functions"
    //% weight=406
    //% block="set %motor to rotate %turnMode at angle %angle || %isDelay  "
    //% angle.min=0  angle.max=359
    //% inlineInputMode=inline
    export function moveToAbsAngle(motor: MotorPostion, turnMode: ServoMotionMode, angle: number, isDelay: DelayMode = DelayMode.AutoDelayStatus): void {
        cancelStraight();
        while (angle < 0) {
            angle += 360
        }
        angle %= 360
        let buf = pins.createBuffer(8)
        buf[0] = 0xFF;
        buf[1] = 0xF9;
        buf[2] = motor;
        buf[3] = 0x00;
        buf[4] = 0x5D;
        buf[5] = (angle >> 8) & 0XFF;
        buf[6] = turnMode;
        buf[7] = (angle >> 0) & 0XFF;
        pins.i2cWriteBuffer(i2cAddr, buf);
        delayMs(4);// 等待不能删除，且禁止有其他任务插入，否则有BUG
        if (isDelay) {
            motorDelay(0.5, SportsMode.Second)
        }
    }

    /**
     * Stop a motor.
     * @param motor the motor port, eg: M1
     */
    //% group="Basic functions"
    //% weight=404
    //% block="set %motor shutting down the motor"
    export function stop(motor: MotorPostion): void {
        cancelStraight();
        __stop(motor);
    }

    export function __stop(motor: MotorPostion): void {
        let buf = pins.createBuffer(8)
        buf[0] = 0xFF;
        buf[1] = 0xF9;
        buf[2] = motor;
        buf[3] = 0x00;
        buf[4] = 0x5F;
        buf[5] = 0x00;
        buf[6] = 0xF5;
        buf[7] = 0x00;
        pins.i2cWriteBuffer(i2cAddr, buf);
    }

    export function __start(motor: MotorPostion, direction: MovementDirection, speed: number): void {
        let buf = pins.createBuffer(8)
        buf[0] = 0xFF;
        buf[1] = 0xF9;
        buf[2] = motor;
        buf[3] = direction;
        buf[4] = 0x60;
        buf[5] = Math.floor(speed);
        buf[6] = 0xF5;
        buf[7] = 0x00;
        pins.i2cWriteBuffer(i2cAddr, buf);
    }

    /**
     * Start a motor at a given speed; a negative speed turns it the other way.
     * @param motor the motor port, eg: M1
     * @param speed speed in percent from -100 to 100, eg: 50
     */
    //% group="Basic functions"
    //% weight=403
    //% block="set the speed of %motor to %speed \\% and start the motor"
    //% speed.min=-100  speed.max=100
    export function start(motor: MotorPostion, speed: number): void {
        if (speed < -100) {
            speed = -100
        }else if (speed > 100) {
            speed = 100
        }
        cancelStraight();
        let direction = speed > 0 ? MovementDirection.CW : MovementDirection.CCW
        __start(motor, direction, Math.abs(speed))
    }

    export function readAngle(motor: MotorPostion): number {
        delayMs(4)
        let buf = pins.createBuffer(8);
        buf[0] = 0xFF;
        buf[1] = 0xF9;
        buf[2] = motor;
        buf[3] = 0x00;
        buf[4] = 0x46;
        buf[5] = 0x00;
        buf[6] = 0xF5;
        buf[7] = 0x00;
        pins.i2cWriteBuffer(i2cAddr, buf);
        delayMs(4)
        let arr = pins.i2cReadBuffer(i2cAddr, 4);
        return (arr[3] << 24) | (arr[2] << 16) | (arr[1] << 8) | (arr[0]);
    }

    /**
     * Absolute angle of a motor, in degrees (0-359).
     * @param motor the motor port, eg: M1
     */
    //% group="Basic functions"
    //% weight=402
    //%block="%motor absolute angular value"
    export function readAbsAngle(motor: MotorPostion): number {
        let position = readAngle(motor)
        while (position < 0) {
            position += 3600;
        }
        return (position % 3600) * 0.1;
    }

    /**
     * Angle turned by a motor since its relative angle was last set to zero, in degrees.
     * @param motor the motor port, eg: M1
     */
    //% group="Basic functions"
    //% weight=402
    //%block="%motor relative angular value"
    export function readRelAngle(motor: MotorPostion): number {
        return (readAngle(motor) - relativeAngularArr[motor - 1]) * 0.1;
    }

    /**
     * Current speed of a motor, in turns per second.
     * @param motor the motor port, eg: M1
     */
    //% group="Basic functions"
    //% weight=400
    //%block="%motor speed (laps/sec)"
    export function readSpeed(motor: MotorPostion): number {
        delayMs(4)
        let buf = pins.createBuffer(8)
        buf[0] = 0xFF;
        buf[1] = 0xF9;
        buf[2] = motor;
        buf[3] = 0x00;
        buf[4] = 0x47;
        buf[5] = 0x00;
        buf[6] = 0xF5;
        buf[7] = 0x00;
        pins.i2cWriteBuffer(i2cAddr, buf);
        delayMs(4)
        let arr = pins.i2cReadBuffer(i2cAddr, 2);
        let retData = (arr[1] << 8) | (arr[0]);
        return Math.floor(retData / 3.6) * 0.01;
    }

    /**
     * Return a motor to its zero position.
     * @param motor the motor port, eg: M1
     */
    //% group="Basic functions"
    //% weight=399
    //%block="set servo %motor to zero"
    export function reset(motor: MotorPostion): void {
        cancelStraight();
        let buf = pins.createBuffer(8)
        buf[0] = 0xFF;
        buf[1] = 0xF9;
        buf[2] = motor;
        buf[3] = 0x00;
        buf[4] = 0x1D;
        buf[5] = 0x00;
        buf[6] = 0xF5;
        buf[7] = 0x00;
        pins.i2cWriteBuffer(i2cAddr, buf);
        relativeAngularArr[motor - 1] = 0;
        motorDelay(1, SportsMode.Second)
    }

    /**
     * Set the relative angle of a motor to zero.
     * @param motor the motor port, eg: M1
     */
    //% group="Basic functions"
    //% weight=399
    //%block="set servo %motor relative angular to zero"
    export function resetRelAngleValue(motor: MotorPostion) {
        relativeAngularArr[motor - 1] = readAngle(motor);
    }

    export function setServoSpeed(speed: number): void {
        if(speed < 0) speed = 0;
        speed *= 9;
        servoSpeedGlobal = speed;
        let buf = pins.createBuffer(8)
        buf[0] = 0xFF;
        buf[1] = 0xF9;
        buf[2] = 0x00;
        buf[3] = 0x00;
        buf[4] = 0x77;
        buf[5] = (speed >> 8) & 0XFF;
        buf[6] = 0x00;
        buf[7] = (speed >> 0) & 0XFF;
        pins.i2cWriteBuffer(i2cAddr, buf);

    }

    /**
     * Choose which motors drive the left and right wheels.
     * @param motor_l left wheel motor, eg: M1
     * @param motor_r right wheel motor, eg: M2
     */
    //% group="Application functions"
    //% weight=410
    //%block="set the running motor to left wheel %motor_l right wheel %motor_r"
    export function setComboMotor(motor_l: MotorPostion, motor_r: MotorPostion): void {
        motorLeftGlobal = motor_l;
        motorRightGlobal = motor_r;
    }

    /**
     * Move the robot forward or backward continuously. With straight-line control or a path correction set, the wheels are monitored until another motor block is used.
     * @param speed speed in percent, eg: 50
     * @param direction forward or backward
     */
    //% group="Application functions"
    //% weight=409
    //%block="Set %speed\\% speed and move %direction"
    //% speed.min=0  speed.max=100
    export function comboRun(speed: number, direction: VerticallDirection): void {
        if (speed < 0) {
            speed = 0;
        } else if (speed > 100) {
            speed = 100;
        }
        cancelStraight();
        if (speed > 0 && straightUsable()) {
            const myId = straightRunId;
            control.inBackground(function () {
                straightLoop(myId, speed, direction, 0, 0);
            })
            return;
        }
        __start(motorLeftGlobal, direction % 2 + 1, speed);
        __start(motorRightGlobal, (direction + 1) % 2 + 1, speed);
    }


    /**
     * Stop both wheel motors.
     */
    //% group="Application functions"
    //% weight=406
    //%block="stop movement"
    export function comboStop(): void {
        stop(motorLeftGlobal)
        stop(motorRightGlobal)
    }

    /**
    * The distance length of the motor movement per circle
    */
    //% group="Application functions"
    //% weight=404
    //%block="Set the wheel circumference to %value %unit"
    export function setWheelPerimeter(value: number, unit: Uint): void {
        if(value < 0){
            value = 0;
        }
        if (unit == Uint.inch) {
            degreeToDistance = value * 2.54
        }else{
            degreeToDistance = value
        }
    }

    /**
     * Distance between the two wheels, used to compute rotations.
     * @param value distance between the wheels, eg: 10
     * @param unit cm or inch
     */
    //% group="Application functions"
    //% weight=402
    //%block="set wheelbase (distance between wheels) to %value %unit"
    export function setWheelBase(value: number, unit: Uint): void {
        if(value < 0){
            value = 0;
        }
        if (unit == Uint.inch) {
            wheelBaseDistance = value * 2.54
        }else{
            wheelBaseDistance = value
        }
    }

    /**
     * Move the robot forward or backward by a distance, an angle, a number of turns or a time. With straight-line control or a path correction set, the wheels are monitored during the move.
     * @param speed speed in percent, eg: 50
     * @param direction forward or backward
     * @param value amount to move, eg: 10
     * @param uint unit of the amount
     */
    //% group="Application functions"
    //% weight=403
    //%block="Combination Motor Move at %speed to %direction %value %uint "
    //% speed.min=0  speed.max=100
    //% inlineInputMode=inline
    export function comboMove(speed: number, direction: VerticallDirection, value: number, uint: DistanceAndAngleUnit): void {
        if(speed <= 0){
            return;
        }
        cancelStraight();
        let mode;
        switch (uint) {
            case DistanceAndAngleUnit.Circle:
                mode = SportsMode.Circle;
                break;
            case DistanceAndAngleUnit.Degree:
                mode = SportsMode.Degree;
                break;
            case DistanceAndAngleUnit.Second:
                mode = SportsMode.Second;
                break;
            case DistanceAndAngleUnit.cm:
                value = 360 * value / degreeToDistance
                mode = SportsMode.Degree;
                break;
            case DistanceAndAngleUnit.inch:
                value = 360 * value * 2.54 / degreeToDistance
                mode = SportsMode.Degree;
                break;
        }
        if (straightUsable()) {
            let targetDeg = 0;
            let timeMs = 0;
            if (mode == SportsMode.Second) {
                timeMs = value * 1000;
            } else if (mode == SportsMode.Circle) {
                targetDeg = value * 360;
            } else {
                targetDeg = value;
            }
            // Rien à faire pour une valeur nulle, négative ou sans circonférence de roue réglée.
            if (targetDeg + timeMs > 0 && targetDeg < 10000000) {
                straightLoop(straightRunId, speed, direction, targetDeg, timeMs);
            }
            return;
        }
        setServoSpeed(speed)
        if (direction == VerticallDirection.Up) {
            __move(motorLeftGlobal, MovementDirection.CCW, value, mode)
            __move(motorRightGlobal, MovementDirection.CW, value, mode)
        }
        else {
            __move(motorLeftGlobal, MovementDirection.CW, value, mode)
            __move(motorRightGlobal, MovementDirection.CCW, value, mode)
        }
        motorDelay(value, mode);
    }

    /**
     * Start both wheels with separate speeds; a negative speed turns the wheel backward.
     * @param speed_l left wheel speed from -100 to 100, eg: 50
     * @param speed_r right wheel speed from -100 to 100, eg: 50
     */
    //% group="Application functions"
    //% weight=402
    //%block="set the left wheel speed at %speed_l \\%, right wheel speed at %speed_r \\% and start the motor"
    //% speed_l.min=-100  speed_l.max=100 speed_r.min=-100  speed_r.max=100
    export function comboStart(speed_l: number, speed_r: number): void {
        start(motorLeftGlobal, -speed_l);
        start(motorRightGlobal, speed_r);
    }

    /**
     * Turn the robot on itself by an angle; positive angles turn one way, negative the other. Needs the wheel circumference and wheel distance.
     * @param angle rotation angle in degrees, eg: 90
     * @param speed speed in percent, eg: 50
     */
    //% group="Application functions"
    //% weight=400
    //% block="combination Motor rotate by %angle degrees at %speed\\%"
    //% speed.min=0  speed.max=100
    export function comboRotate(angle: number, speed: number): void {
        if (speed <= 0 || angle == 0 || wheelBaseDistance <= 0 || degreeToDistance <= 0) {
            return;
        }
        
        cancelStraight();
        let rotationDirection = angle > 0 ? MovementDirection.CW : MovementDirection.CCW;
        let absoluteAngle = Math.abs(angle);
        
        let radians = absoluteAngle * Math.PI / 180;
        let arcDistance = radians * (wheelBaseDistance / 2);
        let motorDegrees = (arcDistance * 360 * comboRotateCalibrationFactor) / degreeToDistance;
        
        setServoSpeed(speed);
        
        if (rotationDirection == MovementDirection.CW) {
            __move(motorLeftGlobal, MovementDirection.CCW, motorDegrees, SportsMode.Degree);
            __move(motorRightGlobal, MovementDirection.CCW, motorDegrees, SportsMode.Degree);
        } else {
            __move(motorLeftGlobal, MovementDirection.CW, motorDegrees, SportsMode.Degree);
            __move(motorRightGlobal, MovementDirection.CW, motorDegrees, SportsMode.Degree);
        }
        
        motorDelay(motorDegrees, SportsMode.Degree);
    }

    /**
     * Correction factor for robot rotations (1 = no correction).
     * @param factor correction factor, eg: 1
     */
    //% group="Application functions"
    //% weight=401
    //% block="set combo rotate calibration factor to %factor"
    export function setComboRotateCalibration(factor: number): void {
        if (factor <= 0) {
            factor = 1.0;
        }
        comboRotateCalibrationFactor = factor;
    }

    /**
     * Turn straight-line control on or off (off by default). When on, the forward/backward blocks compare the two wheel encoders and slow down the wheel that is ahead.
     * @param on true to keep the wheels in step, eg: true
     */
    //% group="Application functions"
    //% weight=399
    //% block="straight-line control %on"
    //% on.shadow="toggleOnOff" on.defl=true
    export function setStraightControl(on: boolean): void {
        cancelStraight();
        straightEnabled = on;
    }

    /**
     * Compensate a robot that drifts to one side even though both wheels turn equally (wheel size, grip, caster). Start with 0.5 and raise it until the robot runs straight; 0 turns the correction off.
     * @param value correction in percent, eg: 0.5
     * @param side side to steer toward: left if the robot drifts right
     */
    //% group="Application functions"
    //% weight=398
    //% block="correct the path by %value \\% to the %side"
    //% value.min=0 value.max=10
    export function setStraightTrim(value: number, side: TurnSide): void {
        cancelStraight();
        if (value < 0) {
            value = 0;
        } else if (value > 10) {
            value = 10;
        }
        straightTrim = side == TurnSide.Left ? value / 100 : -value / 100;
    }

    /**
     * Strength of the straight-line correction (1 = normal). Raise it if the robot still drifts, lower it if the robot wobbles.
     * @param gain correction strength, eg: 1
     */
    //% group="Application functions"
    //% weight=397
    //% block="set straight-line control gain to %gain"
    //% gain.min=0 gain.max=5
    //% advanced=true
    export function setStraightGain(gain: number): void {
        if (gain < 0) {
            gain = 0;
        }
        straightGain = gain;
    }

    /**
     * Firmware version of the Nezha V2 board.
     */
    //% group="export functions"
    //% weight=320
    //%block="version number"
    export function readVersion(): string {
        let buf = pins.createBuffer(8);
        buf[0] = 0xFF;
        buf[1] = 0xF9;
        buf[2] = 0x00;
        buf[3] = 0x00;
        buf[4] = 0x88;
        buf[5] = 0x00;
        buf[6] = 0x00;
        buf[7] = 0x00;
        pins.i2cWriteBuffer(i2cAddr, buf);
        let version = pins.i2cReadBuffer(i2cAddr, 3);
        return `V ${version[0]}.${version[1]}.${version[2]}`;
    }
}
