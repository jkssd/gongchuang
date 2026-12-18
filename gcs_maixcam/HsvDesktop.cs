using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.NetworkInformation;
using System.Net.Sockets;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text;
using System.Threading.Tasks;
using System.Web.Script.Serialization;
using System.Windows.Forms;

internal sealed class HsvDesktop : Form
{
    private static readonly string[] Labels = { "red", "yellow", "dblue", "green", "black", "lblue" };
    private static readonly string[] Names = { "红色", "黄色", "深蓝", "绿色", "黑色", "浅蓝" };
    private static readonly string[] Fields = { "H 下限", "H 上限", "S 下限", "S 上限", "V 下限", "V 上限" };
    private static readonly JavaScriptSerializer Json = new JavaScriptSerializer();
    private readonly ComboBox address = new ComboBox { Width = 220, DropDownStyle = ComboBoxStyle.DropDown };
    private readonly TextBox key = new TextBox { Width = 155, UseSystemPasswordChar = true };
    private readonly Label status = new Label { AutoSize = true, Padding = new Padding(6), Text = "输入相机 IP 或主机名，或先搜索相机。" };
    private readonly Label sample = new Label { AutoSize = true, MaximumSize = new Size(288, 0), Padding = new Padding(3) };
    private readonly PictureBox preview = new PictureBox { Dock = DockStyle.Fill, SizeMode = PictureBoxSizeMode.Zoom, BackColor = Color.FromArgb(22, 32, 43) };
    private readonly ComboBox color = new ComboBox { Width = 170, DropDownStyle = ComboBoxStyle.DropDownList };
    private readonly NumericUpDown[] inputs = new NumericUpDown[6];
    private readonly NumericUpDown ratio = new NumericUpDown { Minimum = 50, Maximum = 100, Value = 72, Width = 70 };
    private readonly NumericUpDown yolo = new NumericUpDown { Minimum = 40, Maximum = 100, Value = 60, Width = 70 };
    private readonly CheckBox live = new CheckBox { Text = "连续图传", Checked = true, AutoSize = true };
    private readonly CheckBox mask = new CheckBox { Text = "显示 HSV 命中", Checked = true, AutoSize = true };
    private readonly CheckBox enabled = new CheckBox { Text = "启用此颜色的 HSV 条件", AutoSize = true };
    private readonly Timer frames = new Timer { Interval = 850 };
    private readonly Timer sync = new Timer { Interval = 220 };
    private readonly string prefs = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "MaixCamHsv", "connection.txt");
    private Dictionary<string, object> config = Defaults();
    private Uri endpoint;
    private string token;
    private Bitmap original;
    private Rectangle selection;
    private Point mouseStart;
    private bool dragging, fromConfig, fetching, saving, dirty, connecting;
    private int generation;

    [STAThread]
    private static void Main(string[] args)
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        string initial = args.Length > 0 ? args[0] : null;
        Application.Run(new HsvDesktop(initial));
    }

    private static Dictionary<string, object> Defaults()
    {
        return new Dictionary<string, object> {
            {"lblue", new[] {81,101,55,165,32,246}}, {"dblue", new[] {103,123,155,255,32,246}},
            {"ratio",72}, {"yolo_keep",60}
        };
    }

    private HsvDesktop(string initial)
    {
        Text = "MaixCam2 物料 HSV 调试工具";
        Width = 1140; Height = 780; MinimumSize = new Size(910, 650);
        Font = new Font("Microsoft YaHei UI", 10);
        var layout = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 2, RowCount = 3, Padding = new Padding(10) };
        layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100)); layout.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 300));
        layout.RowStyles.Add(new RowStyle(SizeType.AutoSize)); layout.RowStyles.Add(new RowStyle(SizeType.Percent, 100)); layout.RowStyles.Add(new RowStyle(SizeType.AutoSize));
        Controls.Add(layout);
        var top = new FlowLayoutPanel { AutoSize = true, Dock = DockStyle.Fill, WrapContents = true, Padding = new Padding(0, 0, 0, 8) };
        top.Controls.Add(Title("相机 IP / 主机名")); top.Controls.Add(address);
        top.Controls.Add(Button("搜索相机", async () => await Discover()));
        top.Controls.Add(Title("访问密钥")); top.Controls.Add(key);
        top.Controls.Add(Button("连接", async () => await Connect()));
        top.Controls.Add(Button("Wi-Fi 设置", () => Process.Start("ms-settings:network-wifi")));
        layout.Controls.Add(top, 0, 0); layout.SetColumnSpan(top, 2);
        layout.Controls.Add(preview, 0, 1);
        var sidebar = new FlowLayoutPanel { Dock = DockStyle.Fill, FlowDirection = FlowDirection.TopDown, WrapContents = false, AutoScroll = true, Padding = new Padding(10, 0, 0, 0) };
        sidebar.Controls.Add(Title("物料颜色"));
        for (int i = 0; i < Labels.Length; ++i) color.Items.Add(Names[i] + "  " + Labels[i]);
        sidebar.Controls.Add(color); sidebar.Controls.Add(enabled);
        for (int i = 0; i < inputs.Length; ++i)
        {
            inputs[i] = new NumericUpDown { Minimum = 0, Maximum = i < 2 ? 179 : 255, Width = 72 };
            sidebar.Controls.Add(Row(Fields[i], inputs[i]));
            inputs[i].ValueChanged += delegate { Changed(); };
        }
        sidebar.Controls.Add(Row("HSV 命中 %", ratio)); sidebar.Controls.Add(Row("强冲突 %", yolo));
        sidebar.Controls.Add(Button("用框选区域取色", Pick));
        sidebar.Controls.Add(Button("立即同步", async () => await Flush()));
        sidebar.Controls.Add(live); sidebar.Controls.Add(mask);
        sidebar.Controls.Add(Button("抓取一帧", async () => await RefreshFrame()));
        sidebar.Controls.Add(Title("在图像中拖框取色，避开框线和反光。")); sidebar.Controls.Add(sample);
        layout.Controls.Add(sidebar, 1, 1);
        layout.Controls.Add(status, 0, 2); layout.SetColumnSpan(status, 2);
        address.Text = "maixcam2-3510.local";
        LoadConnection();
        if (!String.IsNullOrWhiteSpace(initial)) address.Text = initial;
        color.SelectedIndexChanged += delegate { ShowColor(); };
        enabled.CheckedChanged += delegate { Changed(); };
        ratio.ValueChanged += delegate { Changed(); }; yolo.ValueChanged += delegate { Changed(); };
        mask.CheckedChanged += delegate { Render(); };
        color.SelectedIndex = 5;
        preview.MouseDown += delegate(object o, MouseEventArgs e) { if (original == null) return; dragging = true; mouseStart = ImagePoint(e.Location); selection = Rectangle.Empty; };
        preview.MouseMove += delegate(object o, MouseEventArgs e) { if (dragging) Select(ImagePoint(e.Location)); };
        preview.MouseUp += delegate(object o, MouseEventArgs e) { if (dragging) { dragging = false; Select(ImagePoint(e.Location)); ReportSample(); } };
        preview.Paint += delegate(object o, PaintEventArgs e) { if (selection.Width > 0 && original != null) e.Graphics.DrawRectangle(Pens.White, ViewRectangle(selection)); };
        frames.Tick += async delegate { if (live.Checked) await RefreshFrame(); };
        sync.Tick += async delegate { sync.Stop(); await Flush(); };
        FormClosed += delegate { endpoint = null; frames.Stop(); sync.Stop(); if (original != null) original.Dispose(); if (preview.Image != null) preview.Image.Dispose(); };
        if (key.Text.Length > 0 || address.Text.Contains("://")) Shown += async delegate { await Connect(); };
    }

    private static Label Title(string text) { return new Label { Text = text, AutoSize = true, Padding = new Padding(0, 6, 0, 0) }; }
    private static Button Button(string text, Action action) { var b = new Button { Text = text, AutoSize = true }; b.Click += delegate { action(); }; return b; }
    private static Control Row(string name, Control field)
    {
        var row = new FlowLayoutPanel { Width = 245, Height = 31, WrapContents = false, Margin = Padding.Empty };
        row.Controls.Add(new Label { Text = name, Width = 100, Padding = new Padding(0, 4, 0, 0) }); row.Controls.Add(field); return row;
    }

    private string Shade { get { return Labels[Math.Max(0, color.SelectedIndex)]; } }
    private static int[] Range(object value) { return ((IEnumerable<object>)ToObjects(value)).Select(Convert.ToInt32).ToArray(); }
    private static object[] ToObjects(object value)
    {
        if (value is int[]) return ((int[])value).Cast<object>().ToArray();
        var array = (System.Collections.IEnumerable)value;
        return array.Cast<object>().ToArray();
    }

    private void ShowColor()
    {
        fromConfig = true;
        object item;
        bool present = config.TryGetValue(Shade, out item);
        int[] values = present ? Range(item) : new[] { 0, 179, 0, 255, 0, 255 };
        bool blue = Shade == "lblue" || Shade == "dblue";
        enabled.Checked = present; enabled.Enabled = !blue;
        for (int i = 0; i < 6; ++i) inputs[i].Value = values[i];
        ratio.Value = Convert.ToInt32(config["ratio"]); yolo.Value = Convert.ToInt32(config["yolo_keep"]);
        fromConfig = false; Render(); ReportSample();
    }

    private void Changed()
    {
        if (fromConfig) return;
        int[] values = inputs.Select(i => (int)i.Value).ToArray();
        if ((Shade != "red" && values[0] > values[1]) || values[2] > values[3] || values[4] > values[5])
        { status.Text = "请检查 HSV 上下限。只有红色可跨过 H=0。"; return; }
        if (enabled.Checked) config[Shade] = values; else config.Remove(Shade);
        config["ratio"] = (int)ratio.Value; config["yolo_keep"] = (int)yolo.Value;
        dirty = true; sync.Stop(); sync.Start(); Render(); ReportSample();
    }

    private void LoadConnection()
    {
        try
        {
            var lines = File.ReadAllLines(prefs);
            address.Text = lines[0];
            key.Text = Encoding.UTF8.GetString(ProtectedData.Unprotect(Convert.FromBase64String(lines[1]), null, DataProtectionScope.CurrentUser));
        }
        catch (IOException) { } catch (ArgumentException) { } catch (CryptographicException) { } catch (IndexOutOfRangeException) { }
    }

    private void SaveConnection()
    {
        try
        {
            Directory.CreateDirectory(Path.GetDirectoryName(prefs));
            File.WriteAllLines(prefs, new[] { address.Text, Convert.ToBase64String(ProtectedData.Protect(Encoding.UTF8.GetBytes(token), null, DataProtectionScope.CurrentUser)) });
        }
        catch (IOException) { } catch (UnauthorizedAccessException) { } catch (CryptographicException) { }
    }

    private async Task Connect()
    {
        if (connecting) return;
        connecting = true; frames.Stop(); endpoint = null; ++generation;
        try
        {
            string host = address.Text.Trim();
            if (!host.Contains("://")) host = "http://" + (host.Contains(":") ? host : host + ":8001");
            var uri = new Uri(host);
            if (uri.Scheme != Uri.UriSchemeHttp || uri.UserInfo.Length != 0) throw new UriFormatException();
            var match = System.Web.HttpUtility.ParseQueryString(uri.Query)["key"];
            if (!String.IsNullOrWhiteSpace(match)) key.Text = match;
            string access = key.Text.Trim();
            if (access.Length == 0) { status.Text = "请输入访问密钥，或把完整调参链接粘贴到地址栏。"; return; }
            var next = new Uri(uri.GetLeftPart(UriPartial.Authority));
            status.Text = "正在连接 " + next.Host + "…";
            var existing = await Task.Run(() => Json.Deserialize<Dictionary<string, object>>(Encoding.UTF8.GetString(Request(next, access, "/config", null))));
            endpoint = next; token = access; dirty = false; config = existing ?? Defaults(); selection = Rectangle.Empty;
            address.Text = next.Host + (next.Port == 8001 ? "" : ":" + next.Port);
            SaveConnection(); ShowColor(); frames.Start();
            status.Text = "已连接 " + next.Host + "，修改阈值会自动同步。";
            await RefreshFrame();
        }
        catch (Exception ex) { status.Text = "连接失败 · " + ex.Message; }
        finally { connecting = false; }
    }

    private async Task Discover()
    {
        status.Text = "正在局域网搜索 MaixCam2…";
        var found = await Task.Run(() => {
            var devices = new HashSet<string>();
            try
            {
                using (var udp = new UdpClient())
                {
                    udp.EnableBroadcast = true; udp.Client.ReceiveTimeout = 250;
                    byte[] probe = Encoding.ASCII.GetBytes("WIFI1-HSV-DISCOVER");
                    foreach (var nic in NetworkInterface.GetAllNetworkInterfaces())
                    foreach (var ip in nic.GetIPProperties().UnicastAddresses)
                    {
                        if (nic.OperationalStatus != OperationalStatus.Up || ip.Address.AddressFamily != AddressFamily.InterNetwork || IPAddress.IsLoopback(ip.Address) || ip.IPv4Mask == null) continue;
                        byte[] b = ip.Address.GetAddressBytes(), m = ip.IPv4Mask.GetAddressBytes();
                        for (int i = 0; i < 4; ++i) b[i] = (byte)(b[i] | ~m[i]);
                        try { udp.Send(probe, probe.Length, new IPEndPoint(new IPAddress(b), 8001)); } catch (SocketException) { }
                    }
                    var deadline = DateTime.UtcNow.AddSeconds(2);
                    while (DateTime.UtcNow < deadline)
                    {
                        var sender = new IPEndPoint(IPAddress.Any, 0);
                        try { if (Encoding.ASCII.GetString(udp.Receive(ref sender)).StartsWith("WIFI1-HSV ")) devices.Add(sender.Address.ToString()); }
                        catch (SocketException) { }
                    }
                }
                if (devices.Count == 0 && Dns.GetHostAddresses("maixcam2-3510.local").Length > 0) devices.Add("maixcam2-3510.local");
            }
            catch (SocketException) { }
            return devices.ToArray();
        });
        if (found.Length == 0) { status.Text = "未发现相机。确认同一热点后可直接输入相机 IP。"; return; }
        address.Items.Clear(); address.Items.AddRange(found); address.SelectedIndex = 0;
        status.Text = "发现 " + found.Length + " 台相机。选择地址后点击连接。";
    }

    private static byte[] Request(Uri address, string key, string path, string config)
    {
        var uri = new Uri(address, path + "?key=" + Uri.EscapeDataString(key));
        var req = (HttpWebRequest)WebRequest.Create(uri);
        req.Proxy = null; req.Timeout = 5000; req.ReadWriteTimeout = 5000; req.AllowAutoRedirect = false;
        if (config != null)
        {
            var body = Encoding.UTF8.GetBytes(config);
            req.Method = "POST"; req.ContentType = "application/json"; req.ContentLength = body.Length;
            using (var input = req.GetRequestStream()) input.Write(body, 0, body.Length);
        }
        using (var response = req.GetResponse())
        using (var stream = response.GetResponseStream())
        using (var bytes = new MemoryStream()) { stream.CopyTo(bytes); return bytes.ToArray(); }
    }

    private async Task Flush()
    {
        if (endpoint == null || saving || !dirty) return;
        saving = true; dirty = false;
        var dest = endpoint; string access = token, payload = Json.Serialize(config); int link = generation;
        try
        {
            await Task.Run(() => {
                Request(dest, access, "/config", payload);
                var wanted = Json.Deserialize<Dictionary<string, object>>(payload);
                var applied = Json.Deserialize<Dictionary<string, object>>(Encoding.UTF8.GetString(Request(dest, access, "/config", null)));
                if (applied == null || wanted.Any(pair => !applied.ContainsKey(pair.Key) || Json.Serialize(pair.Value) != Json.Serialize(applied[pair.Key])))
                    throw new InvalidOperationException("相机回读的参数不一致，请确认 wifi1 已更新到 v1.0.20。");
            });
            if (link == generation) status.Text = "HSV 阈值已同步到 " + dest.Host + "。";
        }
        catch (Exception ex) { if (link == generation) { status.Text = "同步失败 · " + ex.Message; } }
        finally { saving = false; if (dirty) { sync.Stop(); sync.Start(); } }
    }

    private async Task RefreshFrame()
    {
        if (endpoint == null || fetching) return;
        fetching = true; var dest = endpoint; string access = token; int link = generation;
        try
        {
            var next = await Task.Run(() => {
                using (var bytes = new MemoryStream(Request(dest, access, "/frame", null)))
                using (var image = Image.FromStream(bytes)) return new Bitmap(image);
            });
            if (link != generation || IsDisposed) { next.Dispose(); return; }
            if (original != null) { if (original.Size != next.Size) selection = Rectangle.Empty; original.Dispose(); }
            original = next; Render(); ReportSample();
        }
        catch (Exception ex) { if (link == generation) status.Text = "图传暂不可用 · " + ex.Message; }
        finally { fetching = false; }
    }

    private float Zoom { get { return original == null ? 1 : Math.Min((float)preview.Width / original.Width, (float)preview.Height / original.Height); } }
    private PointF Offset { get { return new PointF((preview.Width - original.Width * Zoom)/2, (preview.Height - original.Height * Zoom)/2); } }
    private Point ImagePoint(Point p)
    {
        var off = Offset; float z = Zoom;
        return new Point(Math.Max(0, Math.Min(original.Width, (int)((p.X-off.X)/z))), Math.Max(0, Math.Min(original.Height, (int)((p.Y-off.Y)/z))));
    }
    private Rectangle ViewRectangle(Rectangle rect)
    {
        var off = Offset; float z = Zoom;
        return new Rectangle((int)(off.X+rect.X*z),(int)(off.Y+rect.Y*z),(int)(rect.Width*z),(int)(rect.Height*z));
    }
    private void Select(Point p) { selection = Rectangle.FromLTRB(Math.Min(p.X,mouseStart.X),Math.Min(p.Y,mouseStart.Y),Math.Max(p.X,mouseStart.X),Math.Max(p.Y,mouseStart.Y)); preview.Invalidate(); }

    private static void Hsv(byte r, byte g, byte b, out int h, out int s, out int v)
    {
        v = Math.Max((int)r, Math.Max(g,b)); int min = Math.Min((int)r, Math.Min(g,b)), d = v-min;
        s = v > 0 ? (int)Math.Round(d*255.0/v) : 0; h = 0;
        if (d == 0) return;
        double angle = v == r ? (g-b)/(double)d : v == g ? 2+(b-r)/(double)d : 4+(r-g)/(double)d;
        h = (int)Math.Round((angle < 0 ? angle+6 : angle)*30) % 180;
    }
    private static bool Match(int h, int s, int v, int[] a)
    {
        return (a[0]<=a[1] ? h>=a[0]&&h<=a[1] : h>=a[0]||h<=a[1]) && s>=a[2]&&s<=a[3]&&v>=a[4]&&v<=a[5];
    }
    private void Render()
    {
        if (original == null) return;
        var image = new Bitmap(original.Width, original.Height, PixelFormat.Format24bppRgb);
        using (var g = Graphics.FromImage(image)) g.DrawImageUnscaled(original, 0, 0);
        if (mask.Checked && enabled.Checked)
        {
            int[] values = inputs.Select(i => (int)i.Value).ToArray();
            var data = image.LockBits(new Rectangle(0,0,image.Width,image.Height),ImageLockMode.ReadWrite,image.PixelFormat);
            try
            {
                byte[] row = new byte[data.Stride];
                for (int y=0; y<image.Height; ++y)
                {
                    IntPtr ptr = IntPtr.Add(data.Scan0,data.Stride*y); Marshal.Copy(ptr,row,0,row.Length);
                    for(int x=0; x<image.Width*3; x+=3)
                    {
                        int h,s,v; Hsv(row[x+2],row[x+1],row[x],out h,out s,out v);
                        if (Match(h,s,v,values)) { row[x]=(byte)((row[x]+255)/2); row[x+1]=(byte)((row[x+1]+230)/2); row[x+2]=(byte)((row[x+2]+30)/2); }
                    }
                    Marshal.Copy(row,0,ptr,row.Length);
                }
            }
            finally { image.UnlockBits(data); }
        }
        var old = preview.Image; preview.Image = image; if (old != null) old.Dispose();
    }

    private List<int>[] Samples()
    {
        var channels = new[] { new List<int>(),new List<int>(),new List<int>() };
        if (original == null) return channels;
        for(int y=selection.Top;y<selection.Bottom;y+=2) for(int x=selection.Left;x<selection.Right;x+=2)
        {
            var p=original.GetPixel(x,y); int h,s,v; Hsv(p.R,p.G,p.B,out h,out s,out v);
            if (Shade == "red" && h >= 90) h -= 180;
            channels[0].Add(h); channels[1].Add(s); channels[2].Add(v);
        }
        return channels;
    }
    private void ReportSample()
    {
        var xs = Samples(); int n = xs[0].Count;
        if (n==0) { sample.Text=""; return; }
        int[] v = inputs.Select(i => (int)i.Value).ToArray(); int hits=0;
        for(int i=0;i<n;++i) if(Match((xs[0][i]+180)%180,xs[1][i],xs[2][i],v)) ++hits;
        sample.Text = "框选命中 " + (100*hits/n) + "% · " + n + " 个采样像素";
    }
    private void Pick()
    {
        var channels=Samples(); int n=channels[0].Count;
        if(n<8) { status.Text="请先在物料表面拖一个小框。"; return; }
        fromConfig=true; enabled.Checked=true;
        for(int i=0;i<3;++i)
        {
            channels[i].Sort(); int margin=i==0?3:12, max=i==0?179:255;
            int a=channels[i][(int)(.08*(n-1))]-margin,b=channels[i][(int)(.92*(n-1))]+margin;
            if(i==0 && Shade=="red") { inputs[0].Value=(a+180)%180; inputs[1].Value=(b+180)%180; }
            else { inputs[i*2].Value=Math.Max(0,a); inputs[i*2+1].Value=Math.Min(max,b); }
        }
        fromConfig=false; Changed();
    }
}
