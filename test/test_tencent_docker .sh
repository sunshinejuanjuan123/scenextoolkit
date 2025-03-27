sceneconverter -i '{"root": "", "anno": "s3://sdc3-gt-label-2/pvbGt/2025_03/2025_03_24/zhiji-L027/autolabel-18566/2025_03_17_14_53_37_L2_zhiji-L027_18566_pvbGt/gt/pvb/pvb_pre.jsonl","case_name": "2025_03_17_14_53_37_L2_zhiji-L027_18566_pvbGt", "frame_num": 0, "video_path": "", "video_url": "", "meta_json": "s3://sdc3-gt-label-2/pvbGt/2025_03/2025_03_24/zhiji-L027/autolabel-18566/2025_03_17_14_53_37_L2_zhiji-L027_18566_pvbGt/meta.json"}' -o /test -d -c --productline zhiji_papgt_prelabel

cd /test/2025_03_17_14_53_37_pilotGtParser/pilotGtParser/ved

python -c 'from scenextoolkit.utils.map_getter import get_tencent_hdmap_from_csv;get_tencent_hdmap_from_csv("bynav_inspva.csv","best.json")'
