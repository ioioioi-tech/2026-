# -*- coding: utf-8 -*-
import glob
import sys

import pdfplumber

pattern = "D:/BaiduNetdiskDownload/*/1.教程资料/2.快速上手/2.快速上手.pdf"
files = glob.glob(pattern)
if not files:
    files = glob.glob("D:/BaiduNetdiskDownload/**/*.pdf", recursive=True)
    files = [f for f in files if "介绍" in f]
print("files:", files)
with pdfplumber.open(files[0]) as pdf:
    print("页数:", len(pdf.pages))
    for i, page in enumerate(pdf.pages):
        t = page.extract_text() or ""
        print(f"===== 第{i+1}页 =====")
        print(t)
