% Runs the main script 30 times; the last printout summarises all runs.
if isfile('tamopso_runs.mat'), delete('tamopso_runs.mat'); end
for runIdx = 1:30
    run('HFASSON_TAMOPSO.m');
end
