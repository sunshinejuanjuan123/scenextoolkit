import os
import sys

argv = sys.argv

input = argv[1]
output = argv[2]

for jsonl_file in os.listdir(input):
    cmd = """python -m scenextoolkit.sceneconverter.papgt2uniscene -i {} \
        -o {} -a ../aoss.conf -c -m -d -u -s private_cloud:s3://e2e-metric/all""".format(os.path.join(input, jsonl_file), output)
    print(cmd)
    os.system(cmd)
    os.system("rm -rf {}".format(output))
