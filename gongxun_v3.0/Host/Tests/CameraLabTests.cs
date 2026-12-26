using System;
using System.Linq;
using System.Windows.Controls;

namespace Gongxun.Host
{
    internal static class CameraLabTests
    {
        private const string Fixture =
            "[video]\nfront = 0\nhand = 2\nwidth = 640\nheight = 480\nfps = 30\nmax_age_ms = 160\n" +
            "still_frames = 3\nstill_px = 2\nmax_offset_px = 90\nmin_fill = 65\nverified = no\n" +
            "[planes]\nraw = 320,240,28,45\ntray = 320,240,25,40\nring = 320,240,34,67\nbase = 320,240,17,26\n" +
            "top = 320,240,30,43\nprocess_deg = 0\nstore_deg = 0\ndigit_score = 55\ndigit_margin = 5\nhough_threshold = 22\n" +
            "[colors]\nred = 0,100,65,10,255,255,168,100,65,179,255,255\nyellow = 18,100,90,38,255,255\n" +
            "blue = 105,120,60,133,255,255\ngreen = 39,65,50,85,255,255\nblack = 0,0,0,179,255,49\n" +
            "cyan = 86,55,95,104,255,255\n";

        private static void Check(bool ok, string test)
        {
            if (!ok) throw new Exception("CameraLab: " + test);
        }

        private static void Reject(Action operation, string name)
        {
            try { operation(); }
            catch (FormatException) { return; }
            Check(false, name);
        }

        internal static void Run()
        {
            var document = CameraLab.CameraDocument.Parse(Fixture);
            Check(document.Width == 640 && document.Height == 480 && !document.GetVerified(), "camera settings loaded");
            Check(document.Vector("planes", "ring").SequenceEqual(new[] {320,240,34,67}), "empty ring radius loaded");
            Check(document.Export() == CameraLab.CameraDocument.Parse(document.Export()).Export(), "canonical read/write");
            document.Put("planes", "ring", "0,479,15,60");
            document.Put("video", "verified", "yes");
            document.Validate();
            Check(document.GetVerified() && document.Vector("planes", "ring")[1] == 479, "edited field retained");
            Reject(() => CameraLab.CameraDocument.Parse(Fixture.Replace("hand = 2", "hand = 0")), "shared camera");
            Reject(() => CameraLab.CameraDocument.Parse(Fixture.Replace("320,240,28,45", "640,240,28,45")), "bad center");
            Reject(() => CameraLab.CameraDocument.Parse(Fixture.Replace("17,26", "17,32")), "overlapping layer radius");
            Reject(() => CameraLab.CameraDocument.Parse(Fixture.Replace("max_age_ms = 160", "max_age_ms = 3")), "bad frame age");
            Reject(() => CameraLab.CameraDocument.Parse(Fixture + "[radar]\nverified = yes"), "camera-only scope");
            Reject(() => CameraLab.CameraDocument.Parse(Fixture.Replace("raw = ", "tray = ")), "duplicate key");
            Check(CameraLab.CameraDocument.ValidTag("\"ed66b8ca-0\"") &&
                !CameraLab.CameraDocument.ValidTag(null) && !CameraLab.CameraDocument.ValidTag("*") &&
                !CameraLab.CameraDocument.ValidTag("W/\"ed66b8ca-0\"") &&
                !CameraLab.CameraDocument.ValidTag("\"tag\r\nX-Malformed: value\""), "strong revision tags only");

            Check(CameraLab.CameraDocument.Hsv(255,0,0).SequenceEqual(new[] {0,255,255}), "red pixel");
            Check(CameraLab.CameraDocument.Hsv(0,255,0).SequenceEqual(new[] {60,255,255}), "green pixel");
            Check(CameraLab.CameraDocument.Hsv(0,0,255).SequenceEqual(new[] {120,255,255}), "blue pixel");
            foreach (int hue in Enumerable.Range(0, 180)) {
                int[] hsv = CameraLab.CameraDocument.SuggestHsv(new[] {hue,205,230}, false);
                CameraLab.CameraDocument.CheckHsv(hsv);
                Check(hsv.Length == (hue < 10 || hue > 169 ? 12 : 6), "circular HSV at " + hue);
            }
            Check(CameraLab.CameraDocument.SuggestHsv(new[] {60,15,18}, true)
                .SequenceEqual(new[] {0,0,0,179,255,40}), "black uses value threshold");

            var controls = (WrapPanel)new CameraLab(()=>"测试占用").Children[0];
            var buttons = controls.Children.OfType<Button>().ToArray();
            Check(buttons[0].IsEnabled && !buttons[1].IsEnabled && !buttons[2].IsEnabled && !buttons[3].IsEnabled,
                "opening panel grants no write or preview from stale state");
            Console.WriteLine("PASS camera lab INI round-trip, bounds, strong tags, HSV wrap and initial WPF state");
        }
    }
}
