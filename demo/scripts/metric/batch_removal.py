import os
from scenextoolkit.utils.aoss import WarpedClient

client = WarpedClient()
rm_cmd = "aws s3 rm {} s3://e2e-metric/ue_scene/{} --only-show-errors --profile private --endpoint-url=http://aoss-v2.st-sh-01.sensecoreapi-oss.cn"

targets = ["2024_07_05_14_59_49_3DGS_UE_L_1m", "2024_07_07_00_58_39_3DGS_UE", "infer_test.py"]

for target in targets:
    print("Deleting {}".format(target))
    if "." in target:
        arg_recursive = ""
    else:
        arg_recursive = "--recursive"

    os.system(rm_cmd.format(arg_recursive, target))

# for key in client.list("private_cloud:s3://e2e-metric/ue_scene"):
#     if not "UE" in key:
#         print(key)
#         os.system(rm_cmd.format(key))
