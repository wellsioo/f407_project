using System;

namespace Gongxun.Host
{
    internal static class FpTests
    {
        internal const string Listen =
            "FP state=listen rx=5 tx=10 type=3 seq=123 permit=1 age=50 x=0 y=0 yaw=0 valid=0 busy=0 step=0 arm=0 pick=0 put=0 a=700 b=550 c=9000 error=-";
        internal const string Running =
            "FP state=run rx=5734 tx=11472 type=4 seq=6201 permit=1 age=8 x=1134 y=550 yaw=9001 valid=1 busy=0 step=8 arm=1 pick=3 put=1 a=8 b=258 c=258 error=-";
        internal const string Terminal =
            "FP state=run rx=18500 tx=37002 type=3 seq=65535 permit=0 age=31 x=2020 y=1991 yaw=0 valid=1 busy=0 step=36 arm=2 pick=12 put=12 a=0 b=0 c=0 error=-";

        private static void Check(bool ok,string note)
        {
            if (!ok) throw new Exception("FP: "+note);
        }

        private static FpStatus Parse(string line) { return FpStatus.Parse(new Frame(line),1000); }

        internal static void Run()
        {
            Check(Parse(Listen).LastPacket.Contains("700, 550 mm") && !Parse(Listen).CanFinish(1001),"listen waypoint");
            Check(Parse(Listen.Replace("type=3","type=2")).LastPacket.Contains("建议"),"advisory");
            Check(Parse(Running).LastPacket.Contains("放加工环") && Parse(Running).LastPacket.Contains("槽 2    环 1"),"arm details");
            Check(!Parse(Listen.Replace("age=50","age=65535")).HasPacket,"no reading yet");
            Check(!Parse(Listen).PiFresh(1300) && !Parse(Listen).Fresh(2000),"Pi and host freshness");
            Check(Parse(Listen.Replace("step=0","step=37"))==null &&
                Parse(Listen.Replace("tx=10","tx=-1"))==null && Parse("FP state=run")==null, "corrupt data");
            Check(Parse(Terminal).CanFinish(1010) && !Parse(Terminal).CanFinish(2000), "recent stop frame");
            foreach (var pair in new[] { "step=36 step=35", "busy=0 busy=1", "arm=2 arm=1", "permit=0 permit=1",
                "valid=1 valid=0", "state=run state=fault", "pick=12 pick=11", "put=12 put=11", "type=3 type=2" }) {
                var parts=pair.Split(' ');
                Check(!Parse(Terminal.Replace(parts[0],parts[1])).CanFinish(1010), pair);
            }

            Check(FpGuard.ReadyLine("252","2148","359.99",uint.MaxValue)=="fp ready 252 2148 35999 4294967295","limits");
            Check(FpGuard.ReadyLine(" 550 ","555","0",579)=="fp ready 550 555 0 579","zero heading");
            Check(FpGuard.DriveCheckLine("500","600","90",1,5)=="fp drivecheck 500 600 9000 1 5" &&
                FpGuard.DriveCheckLine("500","600","90",1,200)=="fp drivecheck 500 600 9000 1 200" &&
                FpGuard.DriveCheckLine("500","600","90",1,4)==null &&
                FpGuard.DriveCheckLine("500","600","90",1,201)==null,"adjustable test RPM bounds");
            Check(Parse(Running+" drivecheck=1 test_rpm=200").DriveCheckRpm==200 &&
                Parse(Running+" drivecheck=1 test_rpm=201").DriveCheckRpm==0,"F407 speed readback");
            Check(FpGuard.ReadyLine("","552","0",579)==null && FpGuard.ReadyLine("251","552","0",579)==null &&
                FpGuard.ReadyLine("252","2149","0",579)==null, "missing or invalid pose");
            foreach (var yaw in new[] { "","-1","360","15.001","1e2" })
                Check(FpGuard.ReadyLine("500","500",yaw,1)==null,"invalid angle "+yaw);

            var profile=new RaceProfile();
            var board=new BoardProfile();
            Check(FpGuard.ReadyProblem(profile,board)!=null,"must sync first");
            profile.BoardHash=profile.Hash;
            board.Known=true; board.Generation=1; board.Hash=profile.Hash;
            board.Mask=8191; board.VerifiedInput=profile["key_input"].Value;
            Check(FpGuard.ReadyProblem(profile,board)!=null,"unverified local measures");
            profile.MeasuredMask=8191;
            string problem=FpGuard.ReadyProblem(profile,board);
            Check(problem==null,"verified profile "+problem);
            board.Mask=8190;
            Check(FpGuard.ReadyProblem(profile,board)!=null,"one missing on board");
            board.Mask=8191; board.VerifiedInput=-1;
            Check(FpGuard.ReadyProblem(profile,board)!=null,"unverified key");
            board.VerifiedInput=profile["key_input"].Value; board.Recovered=true;
            Check(FpGuard.ReadyProblem(profile,board)!=null,"fallback profile");
            Console.WriteLine("PASS FP pose, measured profile, KEY, advice vs execution, fresh stop and counters");
        }
    }
}
