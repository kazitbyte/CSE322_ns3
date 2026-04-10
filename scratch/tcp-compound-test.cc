#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("TcpCompoundTest");

Ptr<PacketSink> sinkPtr;
uint64_t lastTotalRx = 0;

/* ========== CWND TRACER ========== */
static void
CwndTracer(Ptr<OutputStreamWrapper> stream,
           uint32_t oldCwnd,
           uint32_t newCwnd)
{
    *stream->GetStream() << Simulator::Now().GetSeconds()
                          << "\t" << newCwnd << std::endl;
}

/* ========== THROUGHPUT TRACER ========== */
static void
ThroughputTracer(Ptr<OutputStreamWrapper> stream)
{
    Time now = Simulator::Now();
    double cur = (sinkPtr->GetTotalRx() - lastTotalRx) * 8.0 / 1e6; // Mbps

    *stream->GetStream() << now.GetSeconds() << "\t" << cur << std::endl;

    lastTotalRx = sinkPtr->GetTotalRx();

    Simulator::Schedule(MilliSeconds(100), &ThroughputTracer, stream);
}

/* ========== FUNCTION TO CONNECT CWND TRACE ========== */
static void
ConnectCwndTrace(Ptr<OutputStreamWrapper> stream)
{
    Config::ConnectWithoutContext(
        "/NodeList/*/$ns3::TcpL4Protocol/SocketList/*/CongestionWindow",
        MakeBoundCallback(&CwndTracer, stream));
}

int main(int argc, char *argv[])
{
    double simTime = 10.0;

    CommandLine cmd;
    cmd.Parse(argc, argv);

    // Set TCP Compound as default
    Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                       TypeIdValue(TcpLinuxReno::GetTypeId()));

    NodeContainer nodes;
    nodes.Create(2);

    PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate", StringValue("1Gbps"));
    p2p.SetChannelAttribute("Delay", StringValue("100ms"));

    NetDeviceContainer devices = p2p.Install(nodes);

    InternetStackHelper stack;
    stack.Install(nodes);

    Ipv4AddressHelper addr;
    addr.SetBase("10.1.1.0", "255.255.255.0");

    Ipv4InterfaceContainer interfaces = addr.Assign(devices);

    uint16_t port = 50000;

    /* ========== SINK ========== */
    PacketSinkHelper sink("ns3::TcpSocketFactory",
                           InetSocketAddress(Ipv4Address::GetAny(), port));
    ApplicationContainer sinkApp = sink.Install(nodes.Get(1));
    sinkApp.Start(Seconds(0.0));
    sinkApp.Stop(Seconds(simTime));

    sinkPtr = DynamicCast<PacketSink>(sinkApp.Get(0));

    /* ========== SOURCE ========== */
    BulkSendHelper sender("ns3::TcpSocketFactory",
                           InetSocketAddress(interfaces.GetAddress(1), port));
    sender.SetAttribute("MaxBytes", UintegerValue(0));

    ApplicationContainer senderApp = sender.Install(nodes.Get(0));
    senderApp.Start(Seconds(1.0));
    senderApp.Stop(Seconds(simTime));

    /* ========== TRACE FILES ========== */
    AsciiTraceHelper ascii;
    Ptr<OutputStreamWrapper> cwndStream =
        ascii.CreateFileStream("cwnd.dat");

    Ptr<OutputStreamWrapper> thrStream =
        ascii.CreateFileStream("throughput.dat");

    /* ========== CONNECT TRACERS ========== */
    Simulator::Schedule(Seconds(1.05), &ConnectCwndTrace, cwndStream);
    Simulator::Schedule(Seconds(1.1), &ThroughputTracer, thrStream);

    Simulator::Stop(Seconds(simTime));
    Simulator::Run();
    Simulator::Destroy();

    return 0;
}


// ./ns3 run scratch/tcp-compound-test.cc
// NS_LOG=TcpCompound ./ns3 run scratch/tcp-compound-test.cc

