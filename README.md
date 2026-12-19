# CH347 SVF 播放工具

用 CH347 通过 JTAG 播放已有的 **SVF（Serial Vector Format）** 文件。这个仓库提供 Python 源码和样例，不负责生成 SVF，也不是通用 FPGA 下载器。

## 快速上手

1. 准备 CH347、匹配的驱动，以及为目标器件和实际 JTAG 链生成的 SVF 文件。核对目标电平、接地和 JTAG 接线。
2. 在仓库根目录用 Python 运行当前源文件（旧版中文说明里的文件名与当前源码不一致）：

```powershell
python svf_parse.py "path\to\design.svf"
```

3. 只在有权限的测试板上使用；SVF 会执行其包含的 JTAG 操作，可能改写目标。用合适的器件工具确认结果，不要只凭脚本跑完判断烧录成功。

[旧版中文说明](README_CN.md) · [样例文件](TestFile) · [CH347 库目录](py_ch347_libarary) · [许可证](LICENSE)


[更多 OpenChipLab 工具](https://github.com/OpenChipLab)
