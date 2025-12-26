clc; clear;

%% ================== LOAD MODEL (ONLY ONCE) ==================
modelPath = '"C:\Users\EEE LAB\Downloads';
addpath(modelPath);

modelName = 'Transfer_Function ';
load_system(modelName);

%% ================== PARAMETERS ==================
params.Rs = 0.018;
params.Ls = 0.000192;
params.J  = 0.000168;
params.B  = 0.001;
params.KT = 0.232;
params.p  = 4;
params.fsw = 10000;
params.Ts = 1e-4;

s = tf('s');

%% ================== SPEED OPERATING POINTS ==================
%speed_rpm_list = 100:100:3000;
speed_rpm_list = 100;

%% ================== FREQUENCY RANGES ==================
omega_cb = (1/5)*2*pi*params.fsw;
omega_cc_min = 2*pi*params.p*3000/60;
omega_cc_max = omega_cb;

wcc_range   = linspace(omega_cc_min, omega_cc_max, 40);
phi_c_range = linspace(40, 90, 20);

wcs_range   = linspace(20, omega_cc_min/5, 20);
phi_s_range = linspace(40, 80, 15);

%% ================== PLANTS (FOR BODE CHECK) ==================
G_delay = 1/(1.5*params.Ts*s + 1);
G_iq    = 1/(params.Ls*s + params.Rs);
G_inner_plant = G_delay * G_iq;
G_speed = params.KT / (params.J*s + params.B);

%% ================== RESULT STORAGE ==================
results = struct([]);

%% ================== MAIN SPEED LOOP ==================
for idx = 1:length(speed_rpm_list)

    rpm = speed_rpm_list(idx);
    speed_ref = rpm * 2*pi/60;   % rad/s
    fprintf('\nOptimizing for %d rpm\n', rpm);

    best.ITAE = inf;
    best.valid = false;

    %% ========== DESIGN SEARCH ==========
    for wcc = wcc_range
        for phic = phi_c_range

            %% ---- INNER PI ----
            phic_rad = deg2rad(phic);

            A_c = tan(phic_rad - pi/2 ...
                + atan(1.5*wcc*params.Ts) ...
                + atan(wcc*params.Ls/params.Rs));

            mag_c = (1 + 2.25*(params.Ts^2)*(wcc^2)) * ...
                    (params.Rs^2 + (wcc^2)*(params.Ls^2));

            kpq = A_c * sqrt(mag_c) / sqrt(1 + A_c^2);
            kiq = wcc * sqrt(mag_c) / sqrt(1 + A_c^2);

            C_inner = kpq + kiq/s;
            L_inner = C_inner * G_inner_plant;

            %% ---- INNER LOOP STABILITY (BODE ONLY) ----
            [Gm_i, Pm_i] = margin(L_inner);
            if isempty(Pm_i) || isnan(Pm_i) || Pm_i <= 0 || ...
               isempty(Gm_i) || mag2db(Gm_i) <= 0
                continue
            end

            %% ---- SPEED LOOP ----
            for wcs = wcs_range
                if wcs >= wcc/5
                    continue
                end

                for phis = phi_s_range

                    %% ---- SPEED PI ----
                    phis_rad = deg2rad(phis);

                    A_s = tan(phis_rad - pi/2 ...
                        + atan(wcs*params.J/params.B));

                    mag_s = params.KT^2 / ...
                            (params.B^2 + (wcs*params.J)^2);

                    kpN = A_s * sqrt(mag_s) / sqrt(1 + A_s^2);
                    kiN = wcs * sqrt(mag_s) / sqrt(1 + A_s^2);

                    %% ===== UPDATE BASE WORKSPACE =====
                    assignin('base','kpq',kpq);
                    assignin('base','kiq',kiq);
                    assignin('base','kpN',kpN);
                    assignin('base','kiN',kiN);
                    assignin('base','speed_ref',speed_ref);

                    %% ===== RUN SIMULATION (HERE ONLY) =====
                    out = sim(modelName, ...
                        'StopTime','0.5', ...
                        'FastRestart','on');

                    %% ===== READ To-Workspace SIGNAL =====
                    if ~isfield(out,'speed_focTF')
                        continue
                    end

                    t = out.speedfocTF.time;
                    y = out.speedfocTF.signals.values;
                    b = out.torquefoc.signals.values;
                    z = out.torqueref.signals.values;
                 

                    %% ===== ITAE =====
                    e = speed_ref - y;
                    itae1 = trapz(t, t .* abs(e1));

                    e2 = b-a;
                   itae2 = trapz(t, t .* abs(e2));
                   itae = itae1 + itae2

                    %% ===== OPTIMAL CHECK =====
                    if itae < best.ITAE
                        best.ITAE = itae;
                        best.valid = true;

                        best.kpq = kpq; best.kiq = kiq;
                        best.kpN = kpN; best.kiN = kiN;
                        best.wcc = wcc; best.wcs = wcs;
                        best.phic = phic; best.phis = phis;
                    end
                end
            end
        end
    end

    %% ===== SAVE FOR THIS SPEED =====
    if best.valid
        results(idx).speed_rpm = rpm;
        results(idx).ITAE = best.ITAE;
        results(idx).kpq = best.kpq;
        results(idx).kiq = best.kiq;
        results(idx).kpN = best.kpN;
        results(idx).kiN = best.kiN;
        results(idx).wcc = best.wcc;
        results(idx).wcs = best.wcs;
        results(idx).phic = best.phic;
        results(idx).phis = best.phis;
    else
        warning('No valid solution at %d rpm', rpm);
    end
end

%% ================== CLEANUP ==================
set_param(modelName,'FastRestart','off');
close_system(modelName,0);

%% ================== DISPLAY ==================
disp('===== GAIN SCHEDULE RESULTS =====');
disp(results);
