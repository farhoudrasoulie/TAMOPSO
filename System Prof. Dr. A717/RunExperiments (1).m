function RunExperiments()
% Runs TAMOPSO and two comparison variants. The main file is not modified:
% the variants are generated copies. The last printout covers all runs.
nRuns = 30;

src  = fileread('HFASSON_TAMOPSO.m');
call = 'particle, GlobalArchive);';
noMut = strrep(src, 'mutProb     = 0.90;', 'mutProb     = 0;');
pso   = strrep(noMut, 'guide = archive(randi(numel(archive)));', 'guide = archive(1);');
assert(~strcmp(noMut,src) && ~strcmp(pso,noMut), 'Variant text not found in main script.');

codes = {strrep(noMut, call, 'particle, GlobalArchive, ''NoMutation'');'), ...
         strrep(pso,   call, 'particle, GlobalArchive, ''PSO'');')};
files = {'variant_NoMutation.m','variant_PSO.m'};
for v = 1:2
    fid = fopen(files{v},'w');  fwrite(fid, codes{v});  fclose(fid);
end

delete('results_*.mat');
scripts = [{'HFASSON_TAMOPSO.m'}, files];
for variantIdx = 1:numel(scripts)
    for runIdx = 1:nRuns
        runOnce(scripts{variantIdx});
    end
end
end

function runOnce(scriptFile)
% The script's "clear" only empties this function's workspace
run(scriptFile);
end
