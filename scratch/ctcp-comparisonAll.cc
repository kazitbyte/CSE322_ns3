/* =============================================================================
 * ctcp-comparison.cc
 *
 * NS-3 simulation for CTCP assignment.
 *
 * Supports:
 *   – TCP variants : Reno | Veno | Compound | CompoundModified
 *   – Topologies   : wifi-mobile | lrwpan-mobile
 *
 * Varied parameters (driven externally by run_sweep.sh):
 *   numNodes         : 20, 40, 60, 80, 100
 *   numFlows         : 10, 20, 30, 40, 50
 *   packetsPerSecond : 100, 200, 300, 400, 500
 *   nodeSpeed        : 5, 10, 15, 20, 25 m/s   (mobile only)
 *   areaMultiplier   : 1–5  (side = k × txRange)
 *
 * Metrics collected:
 *   – Network throughput (Mb/s)
 *   – End-to-end delay (ms)
 *   – Packet delivery ratio (PDR)
 *   – Packet drop ratio
 *   – Energy consumption (J)         [wireless topologies]
 *   – [BONUS] Per-node throughput    (written to per-node CSV)
 *   – [BONUS] Queue size over time   (sampled every 500 ms)
 *   – [BONUS] Jitter (ms)
 * ============================================================================= */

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
// #include "ns3/queue-disc-module.h"
#include "ns3/sixlowpan-module.h"
#include "ns3/traffic-control-module.h"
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

// ─────────────────────────────────────────────────────────────────────────────
// Topology kind
// ─────────────────────────────────────────────────────────────────────────────
enum class TopologyKind
{
    WIFI_MOBILE,
    LRWPAN_MOBILE
};

// ─────────────────────────────────────────────────────────────────────────────
// Configuration
// ─────────────────────────────────────────────────────────────────────────────
struct ExperimentConfig
{
    std::string variant          = "CompoundModified";
    std::string topology         = "wifi-mobile";
    uint32_t    numNodes         = 20;
    uint32_t    numFlows         = 10;
    uint32_t    packetsPerSecond = 100;
    double      simTime          = 20.0;
    double      warmupTime       = 5.0;
    double      nodeSpeed        = 5.0;
    double      txRange          = 50.0;
    uint32_t    areaMultiplier   = 1;
    uint32_t    packetSizeBytes  = 512;
    uint32_t    run              = 1;

    // Bonus: queue sampling interval
    double queueSampleIntervalSec = 0.5;
};

// ─────────────────────────────────────────────────────────────────────────────
// Aggregate metrics
// ─────────────────────────────────────────────────────────────────────────────
struct Metrics
{
    uint64_t txPackets          = 0;
    uint64_t rxPackets          = 0;
    double   throughputMbps     = 0.0;
    double   meanDelayMs        = 0.0;
    double   jitterMs           = 0.0;      // BONUS
    double   packetDeliveryRatio= 0.0;
    double   packetDropRatio    = 0.0;
    double   energyJ            = 0.0;
};

// ─────────────────────────────────────────────────────────────────────────────
// LR-WPAN energy bookkeeping
// ─────────────────────────────────────────────────────────────────────────────
struct LrwpanEnergyState
{
    lrwpan::MacState currentState = lrwpan::MAC_IDLE;
    Time             lastUpdate   = Seconds(0);
    double           consumedJ    = 0.0;
};

static std::map<uint32_t, LrwpanEnergyState> g_lrwpanEnergy;

static const double g_lrwpanVoltage     = 3.0;
static const double g_lrwpanTxCurrentA  = 0.0174;
static const double g_lrwpanRxCurrentA  = 0.0188;
static const double g_lrwpanIdleCurrentA= 0.000426;
static const double g_lrwpanSleepCurrentA= 0.00002;

// ─────────────────────────────────────────────────────────────────────────────
// BONUS: per-node rx bytes (for per-node throughput)
// ─────────────────────────────────────────────────────────────────────────────
static std::map<uint32_t, uint64_t> g_nodeRxBytes;  // nodeId → bytes received

// ─────────────────────────────────────────────────────────────────────────────
// BONUS: queue size samples
// ─────────────────────────────────────────────────────────────────────────────
struct QueueSample
{
    double   timeS;
    uint32_t size;
};
static std::vector<QueueSample> g_queueSamples;
static NetDeviceContainer       g_wifiDevices;   // filled for wifi only

// ─────────────────────────────────────────────────────────────────────────────
// Helper utilities
// ─────────────────────────────────────────────────────────────────────────────
TopologyKind
ParseTopology(const std::string& v)
{
    if (v == "wifi-mobile")   return TopologyKind::WIFI_MOBILE;
    if (v == "lrwpan-mobile") return TopologyKind::LRWPAN_MOBILE;
    NS_FATAL_ERROR("Unsupported topology: " << v);
}

bool IsWireless    (TopologyKind t) { return t == TopologyKind::WIFI_MOBILE || t == TopologyKind::LRWPAN_MOBILE; }
bool IsIpv6Topology(TopologyKind t) { return t == TopologyKind::LRWPAN_MOBILE; }

std::string
TopologyToString(TopologyKind t)
{
    switch (t)
    {
    case TopologyKind::WIFI_MOBILE:   return "wifi-mobile";
    case TopologyKind::LRWPAN_MOBILE: return "lrwpan-mobile";
    }
    return "unknown";
}

// ─────────────────────────────────────────────────────────────────────────────
// TCP variant configuration
// ─────────────────────────────────────────────────────────────────────────────
void
ConfigureTcpVariant(const std::string& variant)
{
    if (variant == "Reno")
        Config::SetDefault("ns3::TcpL4Protocol::SocketType", TypeIdValue(TcpLinuxReno::GetTypeId()));
    else if (variant == "Veno")
        Config::SetDefault("ns3::TcpL4Protocol::SocketType", TypeIdValue(TcpVeno::GetTypeId()));
    else if (variant == "Compound")
        Config::SetDefault("ns3::TcpL4Protocol::SocketType", TypeIdValue(TcpCompound::GetTypeId()));
    else if (variant == "CompoundModified")
        Config::SetDefault("ns3::TcpL4Protocol::SocketType", TypeIdValue(TcpCompoundModified::GetTypeId()));
    else
        NS_FATAL_ERROR("Unsupported TCP variant: " << variant);

    Config::SetDefault("ns3::TcpSocket::InitialCwnd",         UintegerValue(10));
    Config::SetDefault("ns3::TcpSocket::SegmentSize",         UintegerValue(1024));
    Config::SetDefault("ns3::TcpL4Protocol::RecoveryType",    TypeIdValue(TcpPrrRecovery::GetTypeId()));
}

// ─────────────────────────────────────────────────────────────────────────────
// Mobility
// ─────────────────────────────────────────────────────────────────────────────
Ptr<PositionAllocator>
CreateRandomSquareAllocator(double side)
{
    auto alloc = CreateObject<RandomRectanglePositionAllocator>();
    alloc->SetAttribute("X", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=" + std::to_string(side) + "]"));
    alloc->SetAttribute("Y", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=" + std::to_string(side) + "]"));
    return alloc;
}

void
InstallMobility(NodeContainer nodes, const ExperimentConfig& cfg)
{
    MobilityHelper mob;
    double side = cfg.txRange * static_cast<double>(cfg.areaMultiplier);
    auto alloc  = CreateRandomSquareAllocator(side);
    mob.SetPositionAllocator(alloc);
    mob.SetMobilityModel(
        "ns3::RandomWaypointMobilityModel",
        "Speed",            StringValue("ns3::ConstantRandomVariable[Constant=" + std::to_string(cfg.nodeSpeed) + "]"),
        "Pause",            StringValue("ns3::ConstantRandomVariable[Constant=0.5]"),
        "PositionAllocator",PointerValue(alloc));
    mob.Install(nodes);
}

// ─────────────────────────────────────────────────────────────────────────────
// Flow pairs
// ─────────────────────────────────────────────────────────────────────────────
std::vector<std::pair<uint32_t,uint32_t>>
BuildFlowPairs(uint32_t numNodes, uint32_t numFlows)
{
    auto rng = CreateObject<UniformRandomVariable>();
    std::vector<std::pair<uint32_t,uint32_t>> pairs;
    pairs.reserve(numFlows);
    for (uint32_t i = 0; i < numFlows; ++i)
    {
        uint32_t src = rng->GetInteger(0, numNodes-1);
        uint32_t dst = rng->GetInteger(0, numNodes-1);
        while (dst == src) dst = rng->GetInteger(0, numNodes-1);
        pairs.emplace_back(src, dst);
    }
    return pairs;
}

// ─────────────────────────────────────────────────────────────────────────────
// BONUS: per-node receive callback
// ─────────────────────────────────────────────────────────────────────────────
void
RxCallback(uint32_t nodeId, Ptr<const Packet> packet, const Address& /*addr*/)
{
    g_nodeRxBytes[nodeId] += packet->GetSize();
}

// ─────────────────────────────────────────────────────────────────────────────
// Traffic installation — IPv4
// ─────────────────────────────────────────────────────────────────────────────
void
InstallIpv4Traffic(const ExperimentConfig& cfg,
                   const std::vector<std::pair<uint32_t,uint32_t>>& flowPairs,
                   const Ipv4InterfaceContainer& interfaces,
                   NodeContainer nodes)
{
    const std::string dataRate =
        std::to_string(static_cast<uint64_t>(cfg.packetSizeBytes) * cfg.packetsPerSecond * 8) + "bps";
    const uint16_t basePort = 9000;

    for (uint32_t i = 0; i < flowPairs.size(); ++i)
    {
        const uint32_t  src  = flowPairs[i].first;
        const uint32_t  dst  = flowPairs[i].second;
        const uint16_t  port = basePort + i;

        PacketSinkHelper sink("ns3::TcpSocketFactory",
                              InetSocketAddress(Ipv4Address::GetAny(), port));
        ApplicationContainer sinkApps = sink.Install(nodes.Get(dst));
        sinkApps.Start(Seconds(0.0));
        sinkApps.Stop(Seconds(cfg.simTime));

        // BONUS: hook per-node rx bytes
        sinkApps.Get(0)->TraceConnectWithoutContext(
            "Rx", MakeBoundCallback(&RxCallback, dst));

        OnOffHelper sender("ns3::TcpSocketFactory",
                           InetSocketAddress(interfaces.GetAddress(dst), port));
        sender.SetAttribute("DataRate",   DataRateValue(DataRate(dataRate)));
        sender.SetAttribute("PacketSize", UintegerValue(cfg.packetSizeBytes));
        sender.SetAttribute("OnTime",  StringValue("ns3::ConstantRandomVariable[Constant=1]"));
        sender.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));

        ApplicationContainer srcApps = sender.Install(nodes.Get(src));
        srcApps.Start(Seconds(cfg.warmupTime + 0.05 * i));
        srcApps.Stop(Seconds(cfg.simTime));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Traffic installation — IPv6
// ─────────────────────────────────────────────────────────────────────────────
void
InstallIpv6Traffic(const ExperimentConfig& cfg,
                   const std::vector<std::pair<uint32_t,uint32_t>>& flowPairs,
                   const Ipv6InterfaceContainer& interfaces,
                   NodeContainer nodes)
{
    const std::string dataRate =
        std::to_string(static_cast<uint64_t>(cfg.packetSizeBytes) * cfg.packetsPerSecond * 8) + "bps";
    const uint16_t basePort = 9000;

    for (uint32_t i = 0; i < flowPairs.size(); ++i)
    {
        const uint32_t  src  = flowPairs[i].first;
        const uint32_t  dst  = flowPairs[i].second;
        const uint16_t  port = basePort + i;

        PacketSinkHelper sink("ns3::TcpSocketFactory",
                              Inet6SocketAddress(Ipv6Address::GetAny(), port));
        ApplicationContainer sinkApps = sink.Install(nodes.Get(dst));
        sinkApps.Start(Seconds(0.0));
        sinkApps.Stop(Seconds(cfg.simTime));

        sinkApps.Get(0)->TraceConnectWithoutContext(
            "Rx", MakeBoundCallback(&RxCallback, dst));

        OnOffHelper sender("ns3::TcpSocketFactory",
                           Inet6SocketAddress(interfaces.GetAddress(dst, 1), port));
        sender.SetAttribute("DataRate",   DataRateValue(DataRate(dataRate)));
        sender.SetAttribute("PacketSize", UintegerValue(cfg.packetSizeBytes));
        sender.SetAttribute("OnTime",  StringValue("ns3::ConstantRandomVariable[Constant=1]"));
        sender.SetAttribute("OffTime", StringValue("ns3::ConstantRandomVariable[Constant=0]"));

        ApplicationContainer srcApps = sender.Install(nodes.Get(src));
        srcApps.Start(Seconds(cfg.warmupTime + 0.05 * i));
        srcApps.Stop(Seconds(cfg.simTime));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// LR-WPAN energy model
// ─────────────────────────────────────────────────────────────────────────────
double
MacStatePower(lrwpan::MacState state)
{
    switch (state)
    {
    case lrwpan::MAC_SENDING:        return g_lrwpanVoltage * g_lrwpanTxCurrentA;
    case lrwpan::MAC_ACK_PENDING:
    case lrwpan::MAC_CSMA:           return g_lrwpanVoltage * g_lrwpanRxCurrentA;
    case lrwpan::MAC_INACTIVE:       return g_lrwpanVoltage * g_lrwpanSleepCurrentA;
    default:                         return g_lrwpanVoltage * g_lrwpanIdleCurrentA;
    }
}

void
LrwpanMacStateTrace(uint32_t nodeId, lrwpan::MacState oldState, lrwpan::MacState newState)
{
    auto&      state   = g_lrwpanEnergy[nodeId];
    const Time now     = Simulator::Now();
    const double elapsed = (now - state.lastUpdate).GetSeconds();
    if (elapsed > 0.0)
        state.consumedJ += elapsed * MacStatePower(oldState);
    state.currentState = newState;
    state.lastUpdate   = now;
}

void
FinalizeLrwpanEnergy()
{
    const Time end = Simulator::Now();
    for (auto& kv : g_lrwpanEnergy)
    {
        const double el = (end - kv.second.lastUpdate).GetSeconds();
        if (el > 0.0)
        {
            kv.second.consumedJ += el * MacStatePower(kv.second.currentState);
            kv.second.lastUpdate = end;
        }
    }
}

double
SumLrwpanEnergy()
{
    double total = 0.0;
    for (const auto& kv : g_lrwpanEnergy) total += kv.second.consumedJ;
    return total;
}

double
CollectWifiEnergy(const energy::DeviceEnergyModelContainer& models)
{
    double total = 0.0;
    for (auto it = models.Begin(); it != models.End(); ++it)
        total += (*it)->GetTotalEnergyConsumption();
    return total;
}

// ─────────────────────────────────────────────────────────────────────────────
// BONUS: queue sampling callback
// ─────────────────────────────────────────────────────────────────────────────
void
SampleQueueSize(double intervalSec)
{
    uint32_t total = 0;
    for (uint32_t i = 0; i < g_wifiDevices.GetN(); ++i)
    {
        auto dev = DynamicCast<WifiNetDevice>(g_wifiDevices.Get(i));
        if (dev)
        {
            // count packets buffered in the MAC TX queue
            total += static_cast<uint32_t>(dev->GetMac()->GetTxop()->GetWifiMacQueue()->GetNPackets());
        }
    }
    g_queueSamples.push_back({Simulator::Now().GetSeconds(), total});

    // Reschedule
    Simulator::Schedule(Seconds(intervalSec), &SampleQueueSize, intervalSec);
}

// ─────────────────────────────────────────────────────────────────────────────
// Metrics collection — IPv4
// ─────────────────────────────────────────────────────────────────────────────
Metrics
CollectIpv4Metrics(const ExperimentConfig& cfg,
                   FlowMonitorHelper& fh,
                   Ptr<FlowMonitor> mon)
{
    Metrics m;
    mon->CheckForLostPackets();
    auto classifier = DynamicCast<Ipv4FlowClassifier>(fh.GetClassifier());
    const auto& stats = mon->GetFlowStats();
    const uint16_t base = 9000;

    uint64_t totalRxBytes = 0;
    Time     totalDelay   = Seconds(0);
    Time     totalJitter  = Seconds(0);

    for (const auto& kv : stats)
    {
        auto tuple = classifier->FindFlow(kv.first);
        if (tuple.destinationPort < base || tuple.destinationPort >= base + cfg.numFlows)
            continue;

        m.txPackets   += kv.second.txPackets;
        m.rxPackets   += kv.second.rxPackets;
        totalRxBytes  += kv.second.rxBytes;
        totalDelay    += kv.second.delaySum;
        totalJitter   += kv.second.jitterSum;   // BONUS
    }

    const double active  = std::max(0.001, cfg.simTime - cfg.warmupTime);
    m.throughputMbps = totalRxBytes * 8.0 / active / 1e6;

    if (m.rxPackets > 0)
    {
        m.meanDelayMs = totalDelay.GetMilliSeconds()  / static_cast<double>(m.rxPackets);
        m.jitterMs    = totalJitter.GetMilliSeconds()  / static_cast<double>(m.rxPackets); // BONUS
    }
    if (m.txPackets > 0)
    {
        m.packetDeliveryRatio =
            static_cast<double>(m.rxPackets) / static_cast<double>(m.txPackets);
        m.packetDropRatio =
            static_cast<double>(m.txPackets - m.rxPackets) / static_cast<double>(m.txPackets);
    }
    return m;
}

// ─────────────────────────────────────────────────────────────────────────────
// Metrics collection — IPv6
// ─────────────────────────────────────────────────────────────────────────────
Metrics
CollectIpv6Metrics(const ExperimentConfig& cfg,
                   FlowMonitorHelper& fh,
                   Ptr<FlowMonitor> mon)
{
    Metrics m;
    mon->CheckForLostPackets();
    auto classifier = DynamicCast<Ipv6FlowClassifier>(fh.GetClassifier6());
    const auto& stats = mon->GetFlowStats();
    const uint16_t base = 9000;

    uint64_t totalRxBytes = 0;
    Time     totalDelay   = Seconds(0);
    Time     totalJitter  = Seconds(0);

    for (const auto& kv : stats)
    {
        auto tuple = classifier->FindFlow(kv.first);
        if (tuple.destinationPort < base || tuple.destinationPort >= base + cfg.numFlows)
            continue;

        m.txPackets   += kv.second.txPackets;
        m.rxPackets   += kv.second.rxPackets;
        totalRxBytes  += kv.second.rxBytes;
        totalDelay    += kv.second.delaySum;
        totalJitter   += kv.second.jitterSum;
    }

    const double active  = std::max(0.001, cfg.simTime - cfg.warmupTime);
    m.throughputMbps = totalRxBytes * 8.0 / active / 1e6;

    if (m.rxPackets > 0)
    {
        m.meanDelayMs = totalDelay.GetMilliSeconds()  / static_cast<double>(m.rxPackets);
        m.jitterMs    = totalJitter.GetMilliSeconds()  / static_cast<double>(m.rxPackets);
    }
    if (m.txPackets > 0)
    {
        m.packetDeliveryRatio =
            static_cast<double>(m.rxPackets) / static_cast<double>(m.txPackets);
        m.packetDropRatio =
            static_cast<double>(m.txPackets - m.rxPackets) / static_cast<double>(m.txPackets);
    }
    return m;
}

// ─────────────────────────────────────────────────────────────────────────────
// CSV writers
// ─────────────────────────────────────────────────────────────────────────────
void
WriteCsvRow(const ExperimentConfig& cfg, TopologyKind topology, const Metrics& m)
{
    std::filesystem::create_directories("results");
    const std::string path = "results/ctcp-results.csv";
    const bool exists = std::filesystem::exists(path);
    std::ofstream out(path, std::ios::app);

    if (!exists)
    {
        out << "variant,topology,numNodes,numFlows,packetsPerSecond,nodeSpeed,"
               "txRange,areaMultiplier,packetSizeBytes,simTime,run,"
               "throughputMbps,meanDelayMs,jitterMs,"
               "packetDeliveryRatio,packetDropRatio,energyJ,txPackets,rxPackets\n";
    }

    out << cfg.variant          << ","
        << TopologyToString(topology) << ","
        << cfg.numNodes         << ","
        << cfg.numFlows         << ","
        << cfg.packetsPerSecond << ","
        << cfg.nodeSpeed        << ","
        << cfg.txRange          << ","
        << cfg.areaMultiplier   << ","
        << cfg.packetSizeBytes  << ","
        << cfg.simTime          << ","
        << cfg.run              << ","
        << std::fixed << std::setprecision(6)
        << m.throughputMbps     << ","
        << m.meanDelayMs        << ","
        << m.jitterMs           << ","
        << m.packetDeliveryRatio<< ","
        << m.packetDropRatio    << ","
        << m.energyJ            << ","
        << m.txPackets          << ","
        << m.rxPackets          << "\n";
}

// BONUS: per-node throughput
void
WritePerNodeThroughput(const ExperimentConfig& cfg, TopologyKind topology)
{
    std::filesystem::create_directories("results");
    const std::string path = "results/ctcp-per-node-throughput.csv";
    const bool exists = std::filesystem::exists(path);
    std::ofstream out(path, std::ios::app);

    if (!exists)
        out << "variant,topology,numNodes,numFlows,packetsPerSecond,nodeSpeed,run,nodeId,throughputMbps\n";

    const double active = std::max(0.001, cfg.simTime - cfg.warmupTime);
    for (const auto& kv : g_nodeRxBytes)
    {
        double tput = kv.second * 8.0 / active / 1e6;
        out << cfg.variant << ","
            << TopologyToString(topology) << ","
            << cfg.numNodes << "," << cfg.numFlows << ","
            << cfg.packetsPerSecond << "," << cfg.nodeSpeed << ","
            << cfg.run << "," << kv.first << ","
            << std::fixed << std::setprecision(6) << tput << "\n";
    }
}

// BONUS: queue size samples
void
WriteQueueSamples(const ExperimentConfig& cfg, TopologyKind topology)
{
    if (g_queueSamples.empty()) return;
    std::filesystem::create_directories("results");
    const std::string path = "results/ctcp-queue-samples.csv";
    const bool exists = std::filesystem::exists(path);
    std::ofstream out(path, std::ios::app);

    if (!exists)
        out << "variant,topology,numNodes,numFlows,packetsPerSecond,run,timeS,totalQueuePkts\n";

    for (const auto& s : g_queueSamples)
    {
        out << cfg.variant << ","
            << TopologyToString(topology) << ","
            << cfg.numNodes << "," << cfg.numFlows << ","
            << cfg.packetsPerSecond << "," << cfg.run << ","
            << std::fixed << std::setprecision(3) << s.timeS << ","
            << s.size << "\n";
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Console summary
// ─────────────────────────────────────────────────────────────────────────────
void
PrintRunSummary(const ExperimentConfig& cfg, TopologyKind topology, const Metrics& m)
{
    std::cout << "\n=== CTCP Assignment Run ===\n";
    std::cout << "Variant          : " << cfg.variant                  << "\n";
    std::cout << "Topology         : " << TopologyToString(topology)   << "\n";
    std::cout << "Nodes / Flows    : " << cfg.numNodes << " / " << cfg.numFlows << "\n";
    std::cout << "Packets per sec  : " << cfg.packetsPerSecond          << "\n";
    std::cout << "Node speed (m/s) : " << cfg.nodeSpeed                 << "\n";
    std::cout << "Area multiplier  : " << cfg.areaMultiplier            << "\n";
    std::cout << "Run              : " << cfg.run                       << "\n";
    std::cout << "Throughput Mb/s  : " << m.throughputMbps              << "\n";
    std::cout << "Delay ms         : " << m.meanDelayMs                 << "\n";
    std::cout << "Jitter ms        : " << m.jitterMs                    << "\n";
    std::cout << "PDR              : " << m.packetDeliveryRatio          << "\n";
    std::cout << "Drop ratio       : " << m.packetDropRatio              << "\n";
    if (IsWireless(topology))
        std::cout << "Energy J         : " << m.energyJ                 << "\n";
    std::cout << "CSV → results/ctcp-results.csv\n";
}

// =============================================================================
// main
// =============================================================================
int
main(int argc, char* argv[])
{
    ExperimentConfig cfg;

    CommandLine cmd(__FILE__);
    cmd.AddValue("variant",          "Reno|Veno|Compound|CompoundModified",      cfg.variant);
    cmd.AddValue("topology",         "wifi-mobile|lrwpan-mobile",                cfg.topology);
    cmd.AddValue("numNodes",         "Number of nodes",                          cfg.numNodes);
    cmd.AddValue("numFlows",         "Number of flows",                          cfg.numFlows);
    cmd.AddValue("packetsPerSecond", "Packets per second per flow",              cfg.packetsPerSecond);
    cmd.AddValue("simTime",          "Simulation time (s)",                      cfg.simTime);
    cmd.AddValue("warmupTime",       "Warm-up time before measurements (s)",     cfg.warmupTime);
    cmd.AddValue("nodeSpeed",        "Node speed m/s (mobile)",                  cfg.nodeSpeed);
    cmd.AddValue("txRange",          "Transmission range m",                     cfg.txRange);
    cmd.AddValue("areaMultiplier",   "Side = multiplier * txRange",              cfg.areaMultiplier);
    cmd.AddValue("packetSizeBytes",  "Application payload size (B)",             cfg.packetSizeBytes);
    cmd.AddValue("run",              "RNG seed run number",                      cfg.run);
    cmd.Parse(argc, argv);

    // ── Validation ────────────────────────────────────────────────────────────
    if (cfg.numNodes < 2)  NS_FATAL_ERROR("numNodes must be >= 2");
    if (cfg.numFlows < 1)  NS_FATAL_ERROR("numFlows must be >= 1");

    TopologyKind topology = ParseTopology(cfg.topology);

    // LR-WPAN max payload cap (802.15.4 MTU minus headers)
    if (topology == TopologyKind::LRWPAN_MOBILE)
        cfg.packetSizeBytes = std::min<uint32_t>(cfg.packetSizeBytes, 80);

    // ── RNG seeding ───────────────────────────────────────────────────────────
    SeedManager::SetSeed(12345);
    SeedManager::SetRun(cfg.run);

    // ── TCP variant ───────────────────────────────────────────────────────────
    ConfigureTcpVariant(cfg.variant);

    // ── Nodes + mobility ──────────────────────────────────────────────────────
    NodeContainer nodes;
    nodes.Create(cfg.numNodes);
    InstallMobility(nodes, cfg);

    auto flowPairs = BuildFlowPairs(cfg.numNodes, cfg.numFlows);

    // ── Flow monitor ──────────────────────────────────────────────────────────
    FlowMonitorHelper flowHelper;
    Ptr<FlowMonitor>  monitor;

    energy::DeviceEnergyModelContainer wifiEnergyModels;
    Metrics metrics;

    // ══════════════════════════════════════════════════════════════════════════
    // WiFi Mobile topology
    // ══════════════════════════════════════════════════════════════════════════
    if (topology == TopologyKind::WIFI_MOBILE)
    {
        WifiHelper wifi;
        wifi.SetStandard(WIFI_STANDARD_80211g);
        wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager",
                                     "DataMode",    StringValue("ErpOfdmRate24Mbps"),
                                     "ControlMode", StringValue("ErpOfdmRate6Mbps"));

        YansWifiChannelHelper channel;
        channel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
        channel.AddPropagationLoss("ns3::RangePropagationLossModel",
                                   "MaxRange", DoubleValue(cfg.txRange));

        YansWifiPhyHelper phy;
        phy.SetChannel(channel.Create());

        WifiMacHelper mac;
        mac.SetType("ns3::AdhocWifiMac");

        g_wifiDevices = wifi.Install(phy, mac, nodes);

        // Energy model
        BasicEnergySourceHelper srcHelper;
        srcHelper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(100.0));
        auto sources = srcHelper.Install(nodes);
        WifiRadioEnergyModelHelper radioEnergy;
        wifiEnergyModels = radioEnergy.Install(g_wifiDevices, sources);

        // Routing + IP
        AodvHelper aodv;
        InternetStackHelper internet;
        internet.SetRoutingHelper(aodv);
        internet.Install(nodes);

        Ipv4AddressHelper ipv4;
        ipv4.SetBase("10.2.0.0", "255.255.0.0");
        Ipv4InterfaceContainer ifaces = ipv4.Assign(g_wifiDevices);

        InstallIpv4Traffic(cfg, flowPairs, ifaces, nodes);
        monitor = flowHelper.InstallAll();

        // BONUS: queue sampling
        Simulator::Schedule(Seconds(cfg.queueSampleIntervalSec),
                            &SampleQueueSize, cfg.queueSampleIntervalSec);
    }

    // ══════════════════════════════════════════════════════════════════════════
    // LR-WPAN Mobile topology
    // ══════════════════════════════════════════════════════════════════════════
    else
    {
        g_lrwpanEnergy.clear();

        LrWpanHelper lrWpan;
        lrWpan.SetPropagationDelayModel("ns3::ConstantSpeedPropagationDelayModel");
        lrWpan.AddPropagationLossModel("ns3::RangePropagationLossModel",
                                       "MaxRange", DoubleValue(cfg.txRange));

        NetDeviceContainer lrDevs = lrWpan.Install(nodes);
        lrWpan.CreateAssociatedPan(lrDevs, 0x1234);

        for (uint32_t i = 0; i < lrDevs.GetN(); ++i)
        {
            auto dev = DynamicCast<lrwpan::LrWpanNetDevice>(lrDevs.Get(i));
            g_lrwpanEnergy[i] = LrwpanEnergyState{};
            dev->GetMac()->TraceConnectWithoutContext(
                "MacState", MakeBoundCallback(&LrwpanMacStateTrace, i));
        }

        InternetStackHelper internet;
        internet.SetIpv4StackInstall(false);
        internet.Install(nodes);

        SixLowPanHelper sixlowpan;
        NetDeviceContainer sixDevs = sixlowpan.Install(lrDevs);

        Ipv6AddressHelper ipv6;
        ipv6.SetBase(Ipv6Address("2001:1::"), Ipv6Prefix(64));
        Ipv6InterfaceContainer ifaces = ipv6.Assign(sixDevs);
        ifaces.SetForwarding(0, true);
        ifaces.SetDefaultRouteInAllNodes(0);

        InstallIpv6Traffic(cfg, flowPairs, ifaces, nodes);
        monitor = flowHelper.InstallAll();
    }

    // ── Simulate ──────────────────────────────────────────────────────────────
    Simulator::Stop(Seconds(cfg.simTime));
    Simulator::Run();

    // ── Collect metrics ───────────────────────────────────────────────────────
    if (IsIpv6Topology(topology))
    {
        FinalizeLrwpanEnergy();
        metrics          = CollectIpv6Metrics(cfg, flowHelper, monitor);
        metrics.energyJ  = SumLrwpanEnergy();
    }
    else
    {
        metrics = CollectIpv4Metrics(cfg, flowHelper, monitor);
        if (topology == TopologyKind::WIFI_MOBILE)
            metrics.energyJ = CollectWifiEnergy(wifiEnergyModels);
    }

    // ── Write results ─────────────────────────────────────────────────────────
    WriteCsvRow(cfg, topology, metrics);
    WritePerNodeThroughput(cfg, topology);      // BONUS
    WriteQueueSamples(cfg, topology);           // BONUS

    PrintRunSummary(cfg, topology, metrics);

    Simulator::Destroy();
    return 0;
}
