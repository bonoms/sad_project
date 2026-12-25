function [CONSTS, ORBIT, SC, SENSORS, TORQUERS, CTR, INITIAL] = initialize(MODEL)
    % Physical Constants
    CONSTS = init_CONSTS();
    
    % Spacecraft Orbital Parameters
    ORBIT = init_ORBIT(CONSTS);
    
    % Spacecraft Physical Parameters
    SC = init_SC();

    % Initial conditions
    INITIAL.omega = deg2rad(1 * randn(3, 1))*0;
    INITIAL.euler = deg2rad([90 0 0])';
    INITIAL.target = deg2rad([15, 20, 30])';
    
    % Devices
    SENSORS.SS = init_SS(MODEL, SC);
    SENSORS.ST = init_ST(MODEL);
    SENSORS.MM = init_MM(MODEL);
    TORQUERS.MT = init_MT();
    
    % Control
    CTR = init_CTR(MODEL, CONSTS, ORBIT, SC, SENSORS.ST, TORQUERS.MT, INITIAL);
end
