using System;

namespace Gongxun.Host
{
    // 当前 RAM 和断电档案可不同。只有整表读回并核对 hash，才恢复对应的实测勾选。
    internal sealed class BoardProfile
    {
        public bool Known, Recovered;
        public uint Generation, Hash;
        public int Mode, Mask;
        public int VerifiedInput = -1;
        internal const int TeachMarks = 3;
        internal static readonly string[] Modes = { "只恢复参数", "恢复参数并认标记",
            "认标记并整场待赛", "示教范围并认标记" };

        public void Reset()
        {
            Known = Recovered = false;
            Generation = Hash = 0;
            Mode = Mask = 0;
            VerifiedInput = -1;
        }

        public void Read(Frame header)
        {
            int key;
            Reset();
            if (int.TryParse(header.Get("keyok"), out key) && key >= 0 && key <= 2) VerifiedInput = key;
            Known = uint.TryParse(header.Get("gen"), out Generation) &&
                    uint.TryParse(header.Get("saved"), out Hash) &&
                    int.TryParse(header.Get("mask"), out Mask) && Mask >= 0 && Mask < 16384 &&
                    int.TryParse(header.Get("boot"), out Mode) && Mode >= 0 && Mode < Modes.Length &&
                    (header.Get("recovered") == "1" || header.Get("recovered") == "0");
            Recovered = header.Get("recovered") == "1";
        }

        public bool Matches(uint hash)
        {
            return Known && Generation > 0 && Hash == hash;
        }

        public string Summary(RaceProfile p)
        {
            if (!Known) return "尚未读取板上存档";
            if (Generation == 0) return Recovered ? "存档损坏，未自动准备" : "板上暂无存档";
            string match = !Matches(p.Hash) || p.Invalid.Count > 0 ? "与草稿不同" :
                (Mask != p.MeasuredMask ? "实测勾选未同步" : "与草稿一致");
            string note = Recovered ? "已回退，自动准备暂停，核对后重存" : Modes[Mode];
            return "Flash 第 " + Generation + " 版   ·   " + note + "   ·   " + match;
        }
    }
}
