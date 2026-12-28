using System;
using System.Windows;

namespace Gongxun.Host
{
    internal static class Program
    {
        [STAThread]
        private static void Main()
        {
            try
            {
                var application=new Application();
                var desk=new RoadDesk(AppDomain.CurrentDomain.BaseDirectory);
                application.Run(desk.Window);
            }
            catch(Exception ex)
            {
                MessageBox.Show(ex.GetBaseException().Message,"工创搬运 · 上位机",MessageBoxButton.OK,MessageBoxImage.Error);
            }
        }
    }
}
