import pandas as pd
import os

datas_gt = []
datas_3dgs = []
for csv_file in sorted(os.listdir("/data/report")):
    print(csv_file)
    if csv_file.endswith("_3dgs.csv"):
        data = pd.read_csv(csv_file)
        datas_3dgs.append(data)
    elif csv_file.endswith(".csv"):
        if csv_file.endswith("gt.csv") or csv_file.endswith("3dgs.csv"):
            print("skip")
            continue
        data = pd.read_csv(os.path.join("/data/report", csv_file))
        datas_gt.append(data)

pd.concat(datas_gt).to_csv("gt.csv", index=False)
pd.concat(datas_3dgs).to_csv("3dgs.csv", index=False)
