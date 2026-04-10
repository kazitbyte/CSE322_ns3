#include "ns3/aodv-module.h"
#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/energy-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/internet-module.h"
#include "ns3/lr-wpan-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "ns3/sixlowpan-module.h"
#include "ns3/wifi-module.h"
#include "ns3/yans-wifi-helper.h"
#include "ns3/tcp-compound-modified.h"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("CtcpAssignmentRunner");

namespace
{

enum class TopologyKind
{
    WIFI_MOBILE,
    LRWPAN_MOBILE
};

struct ExperimentConfig
{
    std::string variant = "CompoundModified";
    std::string topology = "wifi-mobile";
    uint32_t numNodes = 20;
    uint32_t numFlows = 10;
    uint32_t packetsPerSecond = 100;
    double simTime = 40.0;
    double warmupTime = 5.0;
    double nodeSpeed = 5.0;
    double txRange = 50.0;
    uint32_t areaMultiplier = 1;
    uint32_t packetSizeBytes = 512;
    uint32_t run = 1;
};

struct Metrics
{
    uint64_t txPackets = 0;
    uint64_t rxPackets = 0;
    double throughputMbps = 0.0;
    double meanDelayMs = 0.0;
    double packetDeliveryRatio = 0.0;
    double packetDropRatio = 0.0;
    double energyJ = 0.0;
};

struct LrwpanEnergyState
{
    lrwpan::MacState currentState = lrwpan::MAC_IDLE;
    Time lastUpdate = Seconds(0);
    double consumedJ = 0.0;
};

static std::map<uint32_t, LrwpanEnergyState> g_lrwpanEnergy;
static double g_lrwpanVoltage = 3.0;
static double g_lrwpanTxCurrentA = 0.0174;
static double g_lrwpanRxCurrentA = 0.0188;
static double g_lrwpanIdleCurrentA = 0.000426;
static double g_lrwpanSleepCurrentA = 0.00002;

TopologyKind
ParseTopology(const std::string& value)
{
    if (value == "wifi-mobile")
    {
        return TopologyKind::WIFI_MOBILE;
    }
    if (value == "lrwpan-mobile")
    {
        return TopologyKind::LRWPAN_MOBILE;
    }

    NS_FATAL_ERROR("Unsupported topology: " << value);
}

bool
IsWireless(TopologyKind topology)
{
    return topology == TopologyKind::WIFI_MOBILE || topology == TopologyKind::LRWPAN_MOBILE;
}

bool
IsIpv6Topology(TopologyKind topology)
{
    return topology == TopologyKind::LRWPAN_MOBILE;
}

std::string
TopologyToString(TopologyKind topology)
{
    switch (topology)
    {
    case TopologyKind::WIFI_MOBILE:
        return "wifi-mobile";
    case TopologyKind::LRWPAN_MOBILE:
        return "lrwpan-mobile";
    }

    return "unknown";
}

void
ConfigureTcpVariant(const std::string& variant)
{
    if (variant == "Reno")
    {
        Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                           TypeIdValue(TcpLinuxReno::GetTypeId()));
    }
    else if (variant == "Veno")
    {
        Config::SetDefault("ns3::TcpL4Protocol::SocketType", TypeIdValue(TcpVeno::GetTypeId()));
    }
    else if (variant == "Compound")
    {
        Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                           TypeIdValue(TcpCompound::GetTypeId()));
    }
    else if (variant == "CompoundModified")
    {
        Config::SetDefault("ns3::TcpL4Protocol::SocketType",
                           TypeIdValue(TcpCompoundModified::GetTypeId()));
    }
    else
    {
        NS_FATAL_ERROR("Unsupported TCP variant: " << variant);
    }

    Config::SetDefault("ns3::TcpSocket::InitialCwnd", UintegerValue(10));
    Config::SetDefault("ns3::TcpSocket::SegmentSize", UintegerValue(1024));
    Config::SetDefault("ns3::TcpL4Protocol::RecoveryType",
                       TypeIdValue(TcpPrrRecovery::GetTypeId()));
}

Ptr<PositionAllocator>
CreateRandomSquareAllocator(double sideLength)
{
    Ptr<RandomRectanglePositionAllocator> allocator =
        CreateObject<RandomRectanglePositionAllocator>();
    allocator->SetAttribute("X",
                            StringValue("ns3::UniformRandomVariable[Min=0.0|Max=" +
                                        std::to_string(sideLength) + "]"));
    allocator->SetAttribute("Y",
                            StringValue("ns3::UniformRandomVariable[Min=0.0|Max=" +
                                        std::to_string(sideLength) + "]"));
    return allocator;
}

void
InstallMobility(NodeContainer nodes, TopologyKind topology, const ExperimentConfig& cfg)
{
    MobilityHelper mobility;

    double side = cfg.txRange * static_cast<double>(cfg.areaMultiplier);
    Ptr<PositionAllocator> allocator = CreateRandomSquareAllocator(side);

    mobility.SetPositionAllocator(allocator);
    mobility.SetMobilityModel(
        "ns3::RandomWaypointMobilityModel",
        "Speed",
        StringValue("ns3::ConstantRandomVariable[Constant=" + std::to_string(cfg.nodeSpeed) +
                    "]"),
        "Pause",
        StringValue("ns3::ConstantRandomVariable[Constant=0.5]"),
        "PositionAllocator",
        PointerValue(allocator));

    mobility.Install(nodes);
}

std::vector<std::pair<uint32_t, uint32_t>>
BuildFlowPairs(uint32_t numNodes, uint32_t numFlows)
{
    Ptr<UniformRandomVariable> rng = CreateObject<UniformRandomVariable>();
    std::vector<std::pair<uint32_t, uint32_t>> flowPairs;
    flowPairs.reserve(numFlows);

    for (uint32_t i = 0; i < numFlows; ++i)
    {
        uint32_t src = rng->GetInteger(0, numNodes - 1);
        uint32_t dst = rng->GetInteger(0, numNodes - 1);

        while (dst == src)
        {
            dst = rng->GetInteger(0, numNodes - 1);
        }

        flowPairs.emplace_back(src, dst);
    }

    return flowPairs;
}

void
InstallIpv4Traffic(const ExperimentConfig& cfg,
                   const std::vector<std::pair<uint32_t, uint32_t>>& flowPairs,
                   const Ipv4InterfaceContainer& interfaces,
                   NodeContainer nodes)
{
    const std::string dataRate =
        std::to_string(static_cast<uint64_t>(cfg.packetSizeBytes) * cfg.packetsPerSecond * 8) +
        "bps";
    const uint16_t basePort = 9000;

    for (uint32_t i = 0; i < flowPairs.size(); ++i)
    {
        const uint32_t src = flowPairs[i].first;
        const uint32_t dst = flowPairs[i].second;
        const uint16_t port = basePort + i;

        PacketSinkHelper sink("ns3::TcpSocketFactory",
                              InetSocketAddress(Ipv4Address::GetAny(), port));
        ApplicationContainer sinkApps = sink.Install(nodes.Get(dst));
        sinkApps.Start(Seconds(0.0));
        sinkApps.Stop(Seconds(cfg.simTime));

        OnOffHelper sender("ns3::TcpSocketFactory",
                           InetSocketAddress(interfaces.GetAddress(dst), port));
        sender.SetAttribute("DataRate", DataRateValue(DataRate(dataRate)));
        sender.SetAttribute("PacketSize", UintegerValue(cfg.packetSizeBytes));
        sender.SetAttribute("OnTime", StringValue("ns3::ConstantRandomVariable[Constant=1]"));
        sender.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));

        ApplicationContainer sourceApps = sender.Install(nodes.Get(src));
        sourceApps.Start(Seconds(cfg.warmupTime + 0.05 * i));
        sourceApps.Stop(Seconds(cfg.simTime));
    }
}

void
InstallIpv6Traffic(const ExperimentConfig& cfg,
                   const std::vector<std::pair<uint32_t, uint32_t>>& flowPairs,
                   const Ipv6InterfaceContainer& interfaces,
                   NodeContainer nodes)
{
    const std::string dataRate =
        std::to_string(static_cast<uint64_t>(cfg.packetSizeBytes) * cfg.packetsPerSecond * 8) +
        "bps";
    const uint16_t basePort = 9000;

    for (uint32_t i = 0; i < flowPairs.size(); ++i)
    {
        const uint32_t src = flowPairs[i].first;
        const uint32_t dst = flowPairs[i].second;
        const uint16_t port = basePort + i;

        PacketSinkHelper sink("ns3::TcpSocketFactory",
                              Inet6SocketAddress(Ipv6Address::GetAny(), port));
        ApplicationContainer sinkApps = sink.Install(nodes.Get(dst));
        sinkApps.Start(Seconds(0.0));
        sinkApps.Stop(Seconds(cfg.simTime));

        OnOffHelper sender("ns3::TcpSocketFactory",
                           Inet6SocketAddress(interfaces.GetAddress(dst, 1), port));
        sender.SetAttribute("DataRate", DataRateValue(DataRate(dataRate)));
        sender.SetAttribute("PacketSize", UintegerValue(cfg.packetSizeBytes));
        sender.SetAttribute("OnTime", StringValue("ns3::ConstantRandomVariable[Constant=1]"));
        sender.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));

        ApplicationContainer sourceApps = sender.Install(nodes.Get(src));
        sourceApps.Start(Seconds(cfg.warmupTime + 0.05 * i));
        sourceApps.Stop(Seconds(cfg.simTime));
    }
}

double
MacStatePower(lrwpan::MacState state)
{
    switch (state)
    {
    case lrwpan::MAC_SENDING:
        return g_lrwpanVoltage * g_lrwpanTxCurrentA;
    case lrwpan::MAC_ACK_PENDING:
    case lrwpan::MAC_CSMA:
        return g_lrwpanVoltage * g_lrwpanRxCurrentA;
    case lrwpan::MAC_INACTIVE:
        return g_lrwpanVoltage * g_lrwpanSleepCurrentA;
    case lrwpan::MAC_IDLE:
    case lrwpan::CHANNEL_IDLE:
    case lrwpan::CHANNEL_ACCESS_FAILURE:
    case lrwpan::SET_PHY_TX_ON:
    case lrwpan::MAC_GTS:
    case lrwpan::MAC_CSMA_DEFERRED:
    default:
        return g_lrwpanVoltage * g_lrwpanIdleCurrentA;
    }
}

void
LrwpanMacStateTrace(uint32_t nodeId, lrwpan::MacState oldState, lrwpan::MacState newState)
{
    auto& state = g_lrwpanEnergy[nodeId];
    const Time now = Simulator::Now();
    const double elapsed = (now - state.lastUpdate).GetSeconds();

    if (elapsed > 0.0)
    {
        state.consumedJ += elapsed * MacStatePower(oldState);
    }

    state.currentState = newState;
    state.lastUpdate = now;
}

void
FinalizeLrwpanEnergy()
{
    const Time end = Simulator::Now();
    for (auto& item : g_lrwpanEnergy)
    {
        const double elapsed = (end - item.second.lastUpdate).GetSeconds();
        if (elapsed > 0.0)
        {
            item.second.consumedJ += elapsed * MacStatePower(item.second.currentState);
            item.second.lastUpdate = end;
        }
    }
}

double
SumLrwpanEnergy()
{
    double total = 0.0;
    for (const auto& item : g_lrwpanEnergy)
    {
        total += item.second.consumedJ;
    }
    return total;
}

Metrics
CollectIpv4Metrics(const ExperimentConfig& cfg, FlowMonitorHelper& flowHelper, Ptr<FlowMonitor> monitor)
{
    Metrics metrics;

    monitor->CheckForLostPackets();
    Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier>(flowHelper.GetClassifier());
    const auto stats = monitor->GetFlowStats();
    const uint16_t basePort = 9000;

    uint64_t totalRxBytes = 0;
    Time totalDelay = Seconds(0);

    for (const auto& item : stats)
    {
        const auto tuple = classifier->FindFlow(item.first);
        if (tuple.destinationPort < basePort || tuple.destinationPort >= basePort + cfg.numFlows)
        {
            continue;
        }

        metrics.txPackets += item.second.txPackets;
        metrics.rxPackets += item.second.rxPackets;
        totalRxBytes += item.second.rxBytes;
        totalDelay += item.second.delaySum;
    }

    const double activeTime = std::max(0.001, cfg.simTime - cfg.warmupTime);
    metrics.throughputMbps = totalRxBytes * 8.0 / activeTime / 1e6;

    if (metrics.rxPackets > 0)
    {
        metrics.meanDelayMs = totalDelay.GetMilliSeconds() / static_cast<double>(metrics.rxPackets);
    }

    if (metrics.txPackets > 0)
    {
        metrics.packetDeliveryRatio =
            static_cast<double>(metrics.rxPackets) / static_cast<double>(metrics.txPackets);
        metrics.packetDropRatio =
            static_cast<double>(metrics.txPackets - metrics.rxPackets) /
            static_cast<double>(metrics.txPackets);
    }

    return metrics;
}

Metrics
CollectIpv6Metrics(const ExperimentConfig& cfg, FlowMonitorHelper& flowHelper, Ptr<FlowMonitor> monitor)
{
    Metrics metrics;

    monitor->CheckForLostPackets();
    Ptr<Ipv6FlowClassifier> classifier =
        DynamicCast<Ipv6FlowClassifier>(flowHelper.GetClassifier6());
    const auto stats = monitor->GetFlowStats();
    const uint16_t basePort = 9000;

    uint64_t totalRxBytes = 0;
    Time totalDelay = Seconds(0);

    for (const auto& item : stats)
    {
        const auto tuple = classifier->FindFlow(item.first);
        if (tuple.destinationPort < basePort || tuple.destinationPort >= basePort + cfg.numFlows)
        {
            continue;
        }

        metrics.txPackets += item.second.txPackets;
        metrics.rxPackets += item.second.rxPackets;
        totalRxBytes += item.second.rxBytes;
        totalDelay += item.second.delaySum;
    }

    const double activeTime = std::max(0.001, cfg.simTime - cfg.warmupTime);
    metrics.throughputMbps = totalRxBytes * 8.0 / activeTime / 1e6;

    if (metrics.rxPackets > 0)
    {
        metrics.meanDelayMs = totalDelay.GetMilliSeconds() / static_cast<double>(metrics.rxPackets);
    }

    if (metrics.txPackets > 0)
    {
        metrics.packetDeliveryRatio =
            static_cast<double>(metrics.rxPackets) / static_cast<double>(metrics.txPackets);
        metrics.packetDropRatio =
            static_cast<double>(metrics.txPackets - metrics.rxPackets) /
            static_cast<double>(metrics.txPackets);
    }

    return metrics;
}

void
WriteCsvRow(const ExperimentConfig& cfg, TopologyKind topology, const Metrics& metrics)
{
    std::filesystem::create_directories("results");
    const std::string csvPath = "results/ctcp-results.csv";
    const bool exists = std::filesystem::exists(csvPath);

    std::ofstream out(csvPath, std::ios::app);
    if (!exists)
    {
        out << "variant,topology,numNodes,numFlows,packetsPerSecond,nodeSpeed,txRange,areaMultiplier,"
               "packetSizeBytes,simTime,throughputMbps,meanDelayMs,packetDeliveryRatio,"
               "packetDropRatio,energyJ,txPackets,rxPackets\n";
    }

    out << cfg.variant << ","
        << TopologyToString(topology) << ","
        << cfg.numNodes << ","
        << cfg.numFlows << ","
        << cfg.packetsPerSecond << ","
        << cfg.nodeSpeed << ","
        << cfg.txRange << ","
        << cfg.areaMultiplier << ","
        << cfg.packetSizeBytes << ","
        << cfg.simTime << ","
        << std::fixed << std::setprecision(6)
        << metrics.throughputMbps << ","
        << metrics.meanDelayMs << ","
        << metrics.packetDeliveryRatio << ","
        << metrics.packetDropRatio << ","
        << metrics.energyJ << ","
        << metrics.txPackets << ","
        << metrics.rxPackets << "\n";
}

double
CollectWifiEnergy(const energy::DeviceEnergyModelContainer& wifiEnergyModels)
{
    double total = 0.0;
    for (auto it = wifiEnergyModels.Begin(); it != wifiEnergyModels.End(); ++it)
    {
        total += (*it)->GetTotalEnergyConsumption();
    }
    return total;
}

void
PrintRunSummary(const ExperimentConfig& cfg, TopologyKind topology, const Metrics& metrics)
{
    std::cout << "\n=== CTCP Assignment Run ===\n";
    std::cout << "Variant          : " << cfg.variant << "\n";
    std::cout << "Topology         : " << TopologyToString(topology) << "\n";
    std::cout << "Nodes / Flows    : " << cfg.numNodes << " / " << cfg.numFlows << "\n";
    std::cout << "Packets per sec  : " << cfg.packetsPerSecond << "\n";
    std::cout << "Throughput (Mb/s): " << metrics.throughputMbps << "\n";
    std::cout << "Delay (ms)       : " << metrics.meanDelayMs << "\n";
    std::cout << "PDR              : " << metrics.packetDeliveryRatio << "\n";
    std::cout << "Drop ratio       : " << metrics.packetDropRatio << "\n";
    if (IsWireless(topology))
    {
        std::cout << "Energy (J)       : " << metrics.energyJ << "\n";
    }
    std::cout << "CSV              : results/ctcp-results.csv\n";
}

} // namespace

int
main(int argc, char* argv[])
{
    ExperimentConfig cfg;

    CommandLine cmd(__FILE__);
    cmd.AddValue("variant",
                 "Reno | Veno | Compound | CompoundModified",
                 cfg.variant);
    cmd.AddValue("topology",
                 "wifi-mobile | lrwpan-mobile",
                 cfg.topology);
    cmd.AddValue("numNodes", "Number of nodes", cfg.numNodes);
    cmd.AddValue("numFlows", "Number of flows", cfg.numFlows);
    cmd.AddValue("packetsPerSecond", "Packets per second per flow", cfg.packetsPerSecond);
    cmd.AddValue("simTime", "Simulation time in seconds", cfg.simTime);
    cmd.AddValue("warmupTime", "Warm-up time before traffic starts", cfg.warmupTime);
    cmd.AddValue("nodeSpeed", "Node speed in m/s for mobile topologies", cfg.nodeSpeed);
    cmd.AddValue("txRange", "Transmission range in meters", cfg.txRange);
    cmd.AddValue("areaMultiplier",
                 "Square side = areaMultiplier * txRange for mobile topologies",
                 cfg.areaMultiplier);
    cmd.AddValue("packetSizeBytes", "Application payload size", cfg.packetSizeBytes);
    cmd.AddValue("run", "Seed run number", cfg.run);
    cmd.Parse(argc, argv);

    if (cfg.numNodes < 2)
    {
        NS_FATAL_ERROR("numNodes must be at least 2");
    }

    if (cfg.numFlows < 1)
    {
        NS_FATAL_ERROR("numFlows must be at least 1");
    }

    TopologyKind topology = ParseTopology(cfg.topology);

    if (topology == TopologyKind::LRWPAN_MOBILE)
    {
        cfg.packetSizeBytes = std::min<uint32_t>(cfg.packetSizeBytes, 80);
    }

    SeedManager::SetSeed(12345);
    SeedManager::SetRun(cfg.run);

    ConfigureTcpVariant(cfg.variant);

    NodeContainer nodes;
    nodes.Create(cfg.numNodes);
    InstallMobility(nodes, topology, cfg);

    std::vector<std::pair<uint32_t, uint32_t>> flowPairs = BuildFlowPairs(cfg.numNodes, cfg.numFlows);

    FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor> monitor;
    energy::DeviceEnergyModelContainer wifiEnergyModels;
    Metrics metrics;

    if (topology == TopologyKind::WIFI_MOBILE)
    {
        WifiHelper wifi;
        wifi.SetStandard(WIFI_STANDARD_80211g);
        wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                     "DataMode",
                                     StringValue("ErpOfdmRate24Mbps"),
                                     "ControlMode",
                                     StringValue("ErpOfdmRate6Mbps"));

        YansWifiChannelHelper channel;
        channel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
        channel.AddPropagationLoss("ns3::RangePropagationLossModel",
                                   "MaxRange",
                                   DoubleValue(cfg.txRange));

        YansWifiPhyHelper phy;
        phy.SetChannel(channel.Create());

        WifiMacHelper mac;
        mac.SetType("ns3::AdhocWifiMac");

        NetDeviceContainer devices = wifi.Install(phy, mac, nodes);

        BasicEnergySourceHelper sourceHelper;
        sourceHelper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(100.0));
        energy::EnergySourceContainer sources = sourceHelper.Install(nodes);

        WifiRadioEnergyModelHelper radioEnergy;
        wifiEnergyModels = radioEnergy.Install(devices, sources);

        AodvHelper aodv;
        InternetStackHelper internet;
        internet.SetRoutingHelper(aodv);
        internet.Install(nodes);

        Ipv4AddressHelper ipv4;
        ipv4.SetBase("10.2.0.0", "255.255.0.0");
        Ipv4InterfaceContainer interfaces = ipv4.Assign(devices);

        InstallIpv4Traffic(cfg, flowPairs, interfaces, nodes);
        monitor = flowHelper.InstallAll();
    }
    else
    {
        g_lrwpanEnergy.clear();

        LrWpanHelper lrWpanHelper;
        lrWpanHelper.SetPropagationDelayModel("ns3::ConstantSpeedPropagationDelayModel");
        lrWpanHelper.AddPropagationLossModel("ns3::RangePropagationLossModel",
                                             "MaxRange",
                                             DoubleValue(cfg.txRange));

        NetDeviceContainer lrwpanDevices = lrWpanHelper.Install(nodes);
        lrWpanHelper.CreateAssociatedPan(lrwpanDevices, 0x1234);

        for (uint32_t i = 0; i < lrwpanDevices.GetN(); ++i)
        {
            Ptr<lrwpan::LrWpanNetDevice> dev =
                DynamicCast<lrwpan::LrWpanNetDevice>(lrwpanDevices.Get(i));
            g_lrwpanEnergy[i] = LrwpanEnergyState{};
            dev->GetMac()->TraceConnectWithoutContext("MacState",
                                                      MakeBoundCallback(&LrwpanMacStateTrace, i));
        }

        InternetStackHelper internet;
        internet.SetIpv4StackInstall(false);
        internet.Install(nodes);

        SixLowPanHelper sixlowpan;
        NetDeviceContainer sixDevices = sixlowpan.Install(lrwpanDevices);

        Ipv6AddressHelper ipv6;
        ipv6.SetBase(Ipv6Address("2001:1::"), Ipv6Prefix(64));
        Ipv6InterfaceContainer interfaces = ipv6.Assign(sixDevices);
        interfaces.SetForwarding(0, true);
        interfaces.SetDefaultRouteInAllNodes(0);

        InstallIpv6Traffic(cfg, flowPairs, interfaces, nodes);
        monitor = flowHelper.InstallAll();
    }

    Simulator::Stop(Seconds(cfg.simTime));
    Simulator::Run();

    if (IsIpv6Topology(topology))
    {
        FinalizeLrwpanEnergy();
        metrics = CollectIpv6Metrics(cfg, flowHelper, monitor);
        metrics.energyJ = SumLrwpanEnergy();
    }
    else
    {
        metrics = CollectIpv4Metrics(cfg, flowHelper, monitor);
        if (topology == TopologyKind::WIFI_MOBILE)
        {
            metrics.energyJ = CollectWifiEnergy(wifiEnergyModels);
        }
    }

    WriteCsvRow(cfg, topology, metrics);
    PrintRunSummary(cfg, topology, metrics);

    Simulator::Destroy();
    return 0;
}
