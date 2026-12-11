"""Build the explicitly repaired Nov 2 Proposed without modifying the current core."""
import ctypes as C
import hashlib
import json
from pathlib import Path
import shutil
import subprocess


def build(root, here, output, revision='0ebbbc5'):
    output=Path(output);source=output/'source';binary=output/'bin'
    binary.mkdir(parents=True,exist_ok=True)
    commit=subprocess.check_output(['git','rev-parse',revision+'^{commit}'],cwd=root,text=True).strip()
    for name in subprocess.check_output(['git','ls-tree','-r','--name-only',commit,'src',
                                        'app/run_experiment/common/options_file.c',
                                        'app/run_experiment/common/options_file.h'],cwd=root,text=True).splitlines():
        p=source/name;p.parent.mkdir(parents=True,exist_ok=True)
        p.write_bytes(subprocess.check_output(['git','show',commit+':'+name],cwd=root))
    eskf=source/'src/core/Eskf.c';text=eskf.read_text()
    broken='static bool  (Filter *filter, const ImuSample *sample)'
    fixed='static bool correct_heading(Filter *filter, const ImuSample *sample)'
    if text.count(broken)!=1:raise ValueError('Historical source does not match the documented one-name repair')
    eskf.write_text(text.replace(broken,fixed))
    (source/'repair.patch').write_text('--- original/src/core/Eskf.c\n+++ repaired/src/core/Eskf.c\n@@\n-'+broken+'\n+'+fixed+'\n')
    wrapper=source/'adapter';wrapper.mkdir(exist_ok=True)
    shutil.copy2(here/'common/proposed_trace.c',wrapper/'proposed_trace.c')
    (wrapper/'historical_batch.c').write_text('''#include <stdlib.h>
extern int trace_proposed(const char *,unsigned long,const double *,const double *,const double *,const double *,const unsigned char *,double *,double *);
int run_proposed(const char *config,unsigned long n,const double *dt,const double *acc,const double *gyro,const double *mag,const unsigned char *fresh,double *q) {
 double *states=malloc(sizeof(double)*16*n);if(!states)return -10;
 int status=trace_proposed(config,n,dt,acc,gyro,mag,fresh,q,states);free(states);return status;
}
''')
    paths=['src/core/motion_accel.c','src/core/Eskf.c','src/core/adaptive_noise.c','src/config/fusion_options.c',
           'src/math/utils_math.c','src/pipeline/fusion_pipeline.c','src/pipeline/fusion_calibration.c',
           'app/run_experiment/common/options_file.c','adapter/proposed_trace.c','adapter/historical_batch.c']
    command=['cc','-O3','-fPIC','-shared','-std=c11',*[str(source/p) for p in paths],
             *['-I'+str(source/p) for p in ['src','src/core','src/config','src/math','src/pipeline','app/run_experiment/common']],
             '-lm','-o',str(binary/'proposed.so')]
    subprocess.run(command,check=True)
    info=dict(revision=commit,config_source='config/broad_enu_filtered.conf',gravity_observation_tau_s=1,
              repair='Restore missing correct_heading function identifier only',
              filter_mode='Historical nine-axis ENU; new independent context for every recording',
              compiled_source_sha256={str(p.relative_to(source)):hashlib.sha256(p.read_bytes()).hexdigest()
                                      for p in sorted(source.rglob('*')) if p.is_file()},
              binary_sha256=hashlib.sha256((binary/'proposed.so').read_bytes()).hexdigest(),compiler_command=command)
    (output/'historical_build.json').write_text(json.dumps(info,indent=2))
    return C.CDLL(str(binary/'proposed.so'))
