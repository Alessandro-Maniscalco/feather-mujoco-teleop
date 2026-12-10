using System.IO;
using System.Linq;
using System.Xml.Linq;
using UnityEditor.Android;
// Normal permissions, limited to the attended app's Wi-Fi latency lock.
public sealed class TeleopAndroidPermissions:IPostGenerateGradleAndroidProject {
 public int callbackOrder=>100;
 public void OnPostGenerateGradleAndroidProject(string path){
  var manifest=Path.Combine(path,"src/main/AndroidManifest.xml");var xml=XDocument.Load(manifest);XNamespace android="http://schemas.android.com/apk/res/android";
  foreach(var name in new[]{"android.permission.WAKE_LOCK","android.permission.ACCESS_WIFI_STATE"})
   if(!xml.Root.Elements("uses-permission").Any(e=>(string)e.Attribute(android+"name")==name))xml.Root.AddFirst(new XElement("uses-permission",new XAttribute(android+"name",name)));
  xml.Save(manifest);
 }
}
