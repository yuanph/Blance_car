using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using Windows.Devices.Bluetooth;
using Windows.Devices.Bluetooth.Advertisement;
using Windows.Devices.Bluetooth.GenericAttributeProfile;
using Windows.Storage.Streams;

namespace CarRemote
{
    // The in-box .NET compiler sees per-namespace WinMDs, not the combined SDK Windows.winmd.
    static class WinOperation
    {
        public static Task<T> ToTask<T>(this Windows.Foundation.IAsyncOperation<T> operation)
        {
            var done = new TaskCompletionSource<T>(TaskCreationOptions.RunContinuationsAsynchronously);
            operation.Completed = (op,status) =>
            {
                try
                {
                    if (status==Windows.Foundation.AsyncStatus.Canceled) done.TrySetCanceled();
                    else done.TrySetResult(op.GetResults());
                }
                catch (Exception e) { done.TrySetException(e); }
            };
            return done.Task;
        }
    }
    sealed class Peer
    {
        public ulong Address;
        public BluetoothAddressType Type;
        public string Name;
        public int Rssi;
        public override string ToString()
        {
            return String.Format("{0}    ·    {1:X12}    ·    {2} dBm",
                String.IsNullOrWhiteSpace(Name) ? L.T("未命名设备","Unnamed device") : Name, Address, Rssi);
        }
    }

    sealed class Search : IDisposable
    {
        readonly BluetoothLEAdvertisementWatcher watcher=new BluetoothLEAdvertisementWatcher();
        public Action<Peer> Seen;
        public Action<string> End;
        public void Start()
        {
            watcher.ScanningMode=BluetoothLEScanningMode.Active;
            watcher.Received+=OnReceived;
            watcher.Stopped+=OnStopped;
            watcher.Start();
        }
        void OnReceived(BluetoothLEAdvertisementWatcher s, BluetoothLEAdvertisementReceivedEventArgs e)
        {
            var found=Seen;
            if (found!=null) found(new Peer { Address=e.BluetoothAddress, Type=e.BluetoothAddressType,
                Name=e.Advertisement.LocalName, Rssi=e.RawSignalStrengthInDBm });
        }
        void OnStopped(BluetoothLEAdvertisementWatcher s, BluetoothLEAdvertisementWatcherStoppedEventArgs e)
        {
            var end=End;
            if (end!=null) end(e.Error==BluetoothError.Success ? "" : L.T("扫描中断 ","Scan stopped: ")+e.Error);
        }
        public void Dispose()
        {
            Seen=null; End=null;
            watcher.Received-=OnReceived;
            watcher.Stopped-=OnStopped;
            if (watcher.Status==BluetoothLEAdvertisementWatcherStatus.Started) watcher.Stop();
        }
    }

    sealed class Radio : IDisposable
    {
        public static readonly Guid OutId=new Guid("0000fff2-0000-1000-8000-00805f9b34fb");
        BluetoothLEDevice device;
        readonly List<GattDeviceService> services=new List<GattDeviceService>();
        GattCharacteristic channel;
        GattCharacteristic incoming;
        readonly object rxLock = new object();
        Action<byte[]> receive;
        public static readonly Guid InId=new Guid("0000fff1-0000-1000-8000-00805f9b34fb");
        GattWriteOption option;
        bool disposed;
        public Action Lost;
        public string Mode { get { return option==GattWriteOption.WriteWithoutResponse ? L.T("无响应写入","write without response") : L.T("带响应写入","write with response"); } }
        public static GattWriteOption SelectMode(GattCharacteristicProperties flags)
        {
            if ((flags & GattCharacteristicProperties.WriteWithoutResponse)!=0)
                return GattWriteOption.WriteWithoutResponse;
            if ((flags & GattCharacteristicProperties.Write)!=0)
                return GattWriteOption.WriteWithResponse;
            throw new InvalidOperationException(L.T("FFF2 不支持写入","FFF2 cannot be written"));
        }
        public async Task Connect(Peer peer)
        {
            var dev=await BluetoothLEDevice.FromBluetoothAddressAsync(peer.Address,peer.Type).ToTask();
            if (dev==null) throw new InvalidOperationException(L.T("设备不可用，请先断开手机蓝牙连接","Device unavailable. Disconnect the phone first."));
            if (disposed) { dev.Dispose(); return; }
            device=dev;
            var result=await dev.GetGattServicesAsync(BluetoothCacheMode.Uncached).ToTask();
            if (disposed) { foreach (var service in result.Services) service.Dispose(); return; }
            if (result.Status!=GattCommunicationStatus.Success)
                throw new InvalidOperationException(L.T("服务发现失败 ","Service discovery failed: ")+result.Status);
            services.AddRange(result.Services);
            foreach (var service in services)
            {
                var list=await service.GetCharacteristicsForUuidAsync(OutId,BluetoothCacheMode.Uncached).ToTask();
                if (disposed) return;
                if (list.Status!=GattCommunicationStatus.Success || list.Characteristics.Count==0) continue;
                channel=list.Characteristics[0];
                option=SelectMode(channel.CharacteristicProperties);
                dev.ConnectionStatusChanged+=StatusChanged;
                if (dev.ConnectionStatus!=BluetoothConnectionStatus.Connected)
                    throw new InvalidOperationException(L.T("连接已中断","Connection interrupted"));
                return;
            }
            throw new InvalidOperationException(L.T("找不到遥控写入通道 FFF2，请核对设备","Write channel FFF2 not found. Check the device."));
        }
        Recorder capture;
        bool watching;
        void UpdateLink(BluetoothLEDevice dev,object args)
        {
            var rec=capture;
            if(rec==null) return;
            try
            {
                var p=dev.GetConnectionParameters();
                rec.IntervalUnits=p==null ? 0 : p.ConnectionInterval;
            }
            catch(Exception) { rec.IntervalUnits=0; }
        }
        void ObserveConnection(Recorder rec)
        {
            capture=rec;
            rec.Preference="default";
            try
            {
                device.ConnectionParametersChanged+=UpdateLink;
                watching=true;
                UpdateLink(device,null);
            }
            catch(Exception) { rec.IntervalUnits=0; }
        }
        void StopObserving()
        {
            capture=null;
            if(watching) { device.ConnectionParametersChanged-=UpdateLink; watching=false; }
        }
        public async Task Subscribe(Recorder rec)
        {
            foreach(var service in services)
            {
                if(disposed) return;
                var list=await service.GetCharacteristicsForUuidAsync(InId,BluetoothCacheMode.Uncached).ToTask();
                if(disposed) return;
                if(list.Status!=GattCommunicationStatus.Success || list.Characteristics.Count==0) continue;
                var c=list.Characteristics[0];
                var flags=c.CharacteristicProperties;
                var kind=GattClientCharacteristicConfigurationDescriptorValue.Notify;
                if((flags & GattCharacteristicProperties.Notify)==0)
                {
                    if((flags & GattCharacteristicProperties.Indicate)==0) continue;
                    kind=GattClientCharacteristicConfigurationDescriptorValue.Indicate;
                }
                incoming=c; receive=rec.Receive; c.ValueChanged+=OnData;
                var result=await c.WriteClientCharacteristicConfigurationDescriptorAsync(kind).ToTask();
                if(disposed) return;
                if(result!=GattCommunicationStatus.Success) throw new InvalidOperationException(L.T("订阅 FFF1 失败 ","Subscribing to FFF1 failed: ")+result);
                ObserveConnection(rec);
                rec.Subscribed();
                return;
            }
            throw new InvalidOperationException(L.T("没有找到支持通知的 FFF1 通道","No notifying FFF1 channel found"));
        }
        void OnData(GattCharacteristic source,GattValueChangedEventArgs args)
        {
            lock(rxLock)
            {
                var callback=receive;
                if(callback==null) return;
                using(var reader=DataReader.FromBuffer(args.CharacteristicValue))
                {
                    var bytes=new byte[reader.UnconsumedBufferLength];
                    reader.ReadBytes(bytes);
                    callback(bytes);
                }
            }
        }
        void StatusChanged(BluetoothLEDevice d,object args)
        {
            var lost=Lost;
            if (lost==null) return;
            try { if (d.ConnectionStatus==BluetoothConnectionStatus.Disconnected) lost(); }
            catch (ObjectDisposedException) {}
        }
        public async Task Write(Frame frame)
        {
            if (disposed || device==null || device.ConnectionStatus!=BluetoothConnectionStatus.Connected)
                throw new InvalidOperationException(L.T("蓝牙已断开","Bluetooth disconnected"));
            using (var writer=new DataWriter())
            {
                writer.WriteBytes(frame.Bytes());
                var result=await channel.WriteValueAsync(writer.DetachBuffer(),option).ToTask();
                if (result!=GattCommunicationStatus.Success)
                    throw new InvalidOperationException(L.T("写入失败 ","Write failed: ")+result);
            }
        }
        public void Dispose()
        {
            if (disposed) return;
            disposed=true; Lost=null;
            receive=null;
            StopObserving();
            if(incoming!=null) incoming.ValueChanged-=OnData;
            if (device!=null) device.ConnectionStatusChanged-=StatusChanged;
            foreach (var s in services) s.Dispose();
            if (device!=null) device.Dispose();
        }
    }
}
