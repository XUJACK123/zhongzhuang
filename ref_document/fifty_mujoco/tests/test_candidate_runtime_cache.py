"""Exercise concurrent cold starts and repair without touching the normal cache."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def test_candidate_runtime_cache():
    with tempfile.TemporaryDirectory() as temp:
        env = dict(os.environ, TMPDIR=temp, TMP=temp, TEMP=temp)
        code = ("from fifty_mujoco.envs.sample_env31_realdata import candidate_runtime; "
                "lib=candidate_runtime(.055704); assert lib.estimator_update_qualified")
        workers = [subprocess.Popen([sys.executable,"-c",code],env=env) for _ in range(4)]
        assert [p.wait() for p in workers] == [0]*len(workers)
        lib, = Path(temp).glob("fifty_realdata_runtime/*/runtime.so")
        lib.write_bytes(b"incomplete")
        subprocess.run([sys.executable,"-c",code],env=env,check=True)
        assert lib.stat().st_size > 10
        # Valid library file, but the estimator ABI is missing.
        subprocess.run(["cc","-shared","-fPIC","-x","c","-","-o",str(lib)],
                       input=b"int unrelated(void) { return 0; }",check=True)
        subprocess.run([sys.executable,"-c",code],env=env,check=True)


if __name__ == "__main__":
    test_candidate_runtime_cache()
    print("four cold workers and corrupt-cache recovery passed")
