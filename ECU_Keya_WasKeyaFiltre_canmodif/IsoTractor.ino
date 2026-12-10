// IsoTractor - donnees tracteur (TECU ISO 11783-7) lues sur le bridge ISOBUS
//
// Decode au vol les trames de la CAN ISOBUS :
//   PGN 65093 (0xFE45) relevage arriere : position %, indication "en travail"
//   PGN 65094 (0xFE46) relevage avant   : position %, indication "en travail"
//   PGN 65091 (0xFE43) PTO arriere      : vitesse rpm, embrayage
//   PGN 65097 (0xFE49) vitesse sol      : km/h, sens
//   PGN 65096 (0xFE48) vitesse roues    : km/h
//   PGN 65040..65055 (0xFE10..0xFE1F) distributeurs hydrauliques 0..15 :
//                       etat (bloque/sortie/rentree/flottant) et debit estime %
// et en deduit un work switch pour AgOpenGPS (relevage, PTO et/ou distributeur).
//
// Onglet autonome : stockage EEPROM, page web et parsing POST sont ici.
// EEPROM : TR_EE_ADDR .. +22 octets (le bridge ISO est a 370).

#include <EEPROM.h>

#define TR_EE_ADDR     340
#define TR_EE_MAGIC    0x7B
#define TR_TIMEOUT_MS  2000UL     // donnees "perimees" au-dela

struct IsoTractorCfg
{
  uint8_t  magic;
  uint8_t  enabled;      // 1 = le tracteur pilote le work switch
  uint8_t  hitchMode;    // 0 inactif, 1 position, 2 indication "en travail"
  uint8_t  ptoMode;      // 0 inactif, 1 vitesse, 2 embrayage
  uint8_t  combine;      // 0 ET, 1 OU (si plusieurs sources actives)
  uint8_t  activeLow;    // 1 : travail => workSwitch = 0 (AOG "Active Low")
  uint8_t  hitchInvert;  // 0 : travail si position <= seuil ; 1 : si >= seuil
  uint8_t  hitchOn;      // seuil position, %
  uint8_t  hitchHyst;    // hysteresis position, %
  uint8_t  hydMode;      // 0 inactif, 1 distributeur hydraulique comme source
  uint8_t  hydValve;     // numero ISO du distributeur, 0..15
  uint8_t  hydState;     // travail quand : 0 sortie, 1 rentree, 2 flottant, 3 ouvert (non bloque)
  uint8_t  reserved;
  uint16_t ptoOn;        // seuil PTO, rpm
  uint16_t ptoHyst;      // hysteresis PTO, rpm
  uint16_t delayOnMs;    // delai avant passage en travail
  uint16_t delayOffMs;   // delai avant retour au repos
};
static IsoTractorCfg trCfg;

struct IsoValve { float extPct; float retPct; uint8_t state; uint32_t ms; };

struct IsoTractorData
{
  IsoValve valve[16];
  float    rearHitchPct;   uint8_t rearInWork;    uint32_t msHitchR;
  float    frontHitchPct;  uint8_t frontInWork;   uint32_t msHitchF;
  float    ptoRpm;         uint8_t ptoEngaged;    uint32_t msPto;
  float    groundKmh;      uint8_t groundDir;     uint32_t msGround;
  float    wheelKmh;                              uint32_t msWheel;
  uint32_t frames;
};
static IsoTractorData trData;

static bool     trOut = false, trRawPrev = false;
static uint32_t trRawSince = 0;
static bool     trHitchState = false, trPtoState = false;
static uint8_t  trStatus = 0;     // 0 inactif, 1 le tracteur pilote, 2 repli interrupteur

//---- Config ------------------------------------------------------------------

static void trDefaults()
{
  trCfg.magic = TR_EE_MAGIC;
  trCfg.enabled = 0;
  trCfg.hitchMode = 1;
  trCfg.ptoMode = 0;
  trCfg.combine = 0;
  trCfg.activeLow = 1;
  trCfg.hitchInvert = 0;
  trCfg.hitchOn = 50;
  trCfg.hitchHyst = 5;
  trCfg.hydMode = 0;
  trCfg.hydValve = 1;
  trCfg.hydState = 0;
  trCfg.reserved = 0;
  trCfg.ptoOn = 300;
  trCfg.ptoHyst = 50;
  trCfg.delayOnMs = 500;
  trCfg.delayOffMs = 1000;
}

static void trSave() { EEPROM.put(TR_EE_ADDR, trCfg); }

void isoTractorSetup()
{
  memset(&trData, 0, sizeof(trData));
  trData.rearHitchPct = trData.frontHitchPct = NAN;
  trData.ptoRpm = trData.groundKmh = trData.wheelKmh = NAN;
  for (uint8_t i = 0; i < 16; i++) trData.valve[i].extPct = trData.valve[i].retPct = NAN;

  IsoTractorCfg tmp;
  EEPROM.get(TR_EE_ADDR, tmp);
  if (tmp.magic == TR_EE_MAGIC && tmp.hitchMode <= 2 && tmp.ptoMode <= 2 &&
      tmp.combine <= 1 && tmp.hitchOn <= 100 && tmp.hitchHyst <= 50 &&
      tmp.hydMode <= 1 && tmp.hydValve <= 15 && tmp.hydState <= 3)
    trCfg = tmp;
  else
    trDefaults();
}

//---- Decodage des trames ------------------------------------------------------
// A appeler pour chaque trame lue sur la CAN ISOBUS (hook dans isoDispatch).

void isoTractorOnFrame(uint32_t id, bool ext, const uint8_t *d, uint8_t len)
{
  if (!ext) return;
  uint32_t pgn = (id >> 8) & 0x3FFFF;
  if ((pgn >> 8) != 0xFE) return;               // tous les PGN suivis sont en 0xFExx
  uint32_t now = millis();

  if (pgn >= 0xFE10 && pgn <= 0xFE1F)           // distributeur hydraulique n, debit estime
  {
    if (len < 3) return;
    IsoValve &v = trData.valve[pgn - 0xFE10];
    v.extPct = (d[0] >= 0xFE) ? NAN : (float)d[0] - 125.0f;
    v.retPct = (d[1] >= 0xFE) ? NAN : (float)d[1] - 125.0f;
    v.state  = d[2] & 0x0F;                     // 0 bloque 1 sortie 2 rentree 3 flottant 14 erreur 15 n/d
    v.ms = now;
    trData.frames++;
    return;
  }

  switch (pgn)
  {
    case 0xFE45:                                // relevage arriere
      if (len < 2) return;
      trData.rearHitchPct = (d[0] >= 0xFE) ? NAN : d[0] * 0.4f;
      trData.rearInWork   = (d[1] >> 6) & 0x03;
      trData.msHitchR = now;
      break;

    case 0xFE46:                                // relevage avant
      if (len < 2) return;
      trData.frontHitchPct = (d[0] >= 0xFE) ? NAN : d[0] * 0.4f;
      trData.frontInWork   = (d[1] >> 6) & 0x03;
      trData.msHitchF = now;
      break;

    case 0xFE43:                                // PTO arriere
      if (len < 5) return;
      {
        uint16_t raw = d[0] | ((uint16_t)d[1] << 8);
        trData.ptoRpm     = (raw >= 0xFB00) ? NAN : raw * 0.125f;
        trData.ptoEngaged = (d[4] >> 6) & 0x03;
        trData.msPto = now;
      }
      break;

    case 0xFE49:                                // vitesse sol
      if (len < 8) return;
      {
        uint16_t raw = d[0] | ((uint16_t)d[1] << 8);
        trData.groundKmh = (raw >= 0xFB00) ? NAN : raw * 0.0036f;   // mm/s -> km/h
        trData.groundDir = d[7] & 0x03;
        trData.msGround = now;
      }
      break;

    case 0xFE48:                                // vitesse roues
      if (len < 2) return;
      {
        uint16_t raw = d[0] | ((uint16_t)d[1] << 8);
        trData.wheelKmh = (raw >= 0xFB00) ? NAN : raw * 0.0036f;
        trData.msWheel = now;
      }
      break;

    default:
      return;
  }
  trData.frames++;
}

//---- Work switch --------------------------------------------------------------

static bool trFresh(uint32_t ms, uint32_t now) { return ms != 0 && (now - ms) < TR_TIMEOUT_MS; }

static bool trAlive(uint32_t now)
{
  return trFresh(trData.msHitchR, now) || trFresh(trData.msHitchF, now) ||
         trFresh(trData.msPto, now)    || trFresh(trData.msGround, now) ||
         trFresh(trData.msWheel, now);
}

static bool trHydState = false;

// pinValue : lecture de l'interrupteur materiel. Retourne la valeur a mettre dans
// workSwitch (meme convention que le firmware d'origine, voir activeLow).
// Si les donnees du tracteur manquent, on retombe sur l'interrupteur materiel.
uint8_t isoTractorWorkSwitch(uint8_t pinValue)
{
  if (!trCfg.enabled || (trCfg.hitchMode == 0 && trCfg.ptoMode == 0 && trCfg.hydMode == 0))
  {
    trStatus = 0;
    return pinValue;
  }

  uint32_t now = millis();
  bool known = true;

  if (trCfg.hitchMode)
  {
    if (!trFresh(trData.msHitchR, now)) known = false;
    else if (trCfg.hitchMode == 1)
    {
      if (isnan(trData.rearHitchPct)) known = false;
      else
      {
        float p = trData.rearHitchPct;
        float on = trCfg.hitchOn, h = trCfg.hitchHyst;
        if (!trCfg.hitchInvert)
        {
          if (p <= on)           trHitchState = true;
          else if (p >= on + h)  trHitchState = false;
        }
        else
        {
          if (p >= on)           trHitchState = true;
          else if (p <= on - h)  trHitchState = false;
        }
      }
    }
    else                                          // indication "en travail" du tracteur
    {
      if (trData.rearInWork > 1) known = false;   // 2 erreur, 3 non disponible
      else trHitchState = (trData.rearInWork == 1);
    }
  }

  if (trCfg.ptoMode)
  {
    if (!trAlive(now)) known = false;
    else
    {
      // Le tracteur n'emet la PTO que lorsqu'elle est embrayee : trame absente = arretee.
      bool fresh = trFresh(trData.msPto, now);
      if (trCfg.ptoMode == 1)
      {
        float r = (fresh && !isnan(trData.ptoRpm)) ? trData.ptoRpm : 0.0f;
        if (r >= trCfg.ptoOn)                              trPtoState = true;
        else if (r <= (float)trCfg.ptoOn - trCfg.ptoHyst)  trPtoState = false;
      }
      else trPtoState = fresh && (trData.ptoEngaged == 1);
    }
  }

  if (trCfg.hydMode)
  {
    const IsoValve &v = trData.valve[trCfg.hydValve & 15];
    if (!trFresh(v.ms, now) || v.state >= 14) known = false;      // 14 erreur, 15 n/d
    else
    {
      switch (trCfg.hydState)
      {
        case 0:  trHydState = (v.state == 1); break;              // sortie
        case 1:  trHydState = (v.state == 2); break;              // rentree
        case 2:  trHydState = (v.state == 3); break;              // flottant
        default: trHydState = (v.state >= 1 && v.state <= 3); break;  // ouvert
      }
    }
  }

  if (!known) { trStatus = 2; return pinValue; }

  // ET / OU sur toutes les sources actives
  uint8_t nSrc = 0, nOn = 0;
  if (trCfg.hitchMode) { nSrc++; if (trHitchState) nOn++; }
  if (trCfg.ptoMode)   { nSrc++; if (trPtoState)   nOn++; }
  if (trCfg.hydMode)   { nSrc++; if (trHydState)   nOn++; }
  bool raw = trCfg.combine ? (nOn > 0) : (nOn == nSrc);

  if (raw != trRawPrev) { trRawPrev = raw; trRawSince = now; }
  uint32_t need = raw ? trCfg.delayOnMs : trCfg.delayOffMs;
  if (raw != trOut && (now - trRawSince) >= need) trOut = raw;

  trStatus = 1;
  if (trCfg.activeLow) return trOut ? 0 : 1;
  return trOut ? 1 : 0;
}

//---- Page web -----------------------------------------------------------------
// Print& : accepte l'EthernetClient du serveur web.

// Ajoute un entier (valeur x mul) ou null a un tampon ; retourne la nouvelle position.
static int trPutNum(char *b, int n, int sz, float v, float mul)
{
  if (n >= sz) return n;
  if (isnan(v)) return n + snprintf(b + n, sz - n, "null");
  return n + snprintf(b + n, sz - n, "%ld", lroundf(v * mul));
}

// GET /tractor -> valeurs en direct. Une seule ecriture reseau (pas de float printf).
// hp et v sont en dixiemes (JS divise par 10) ; pto, debits en unites.
void isoTractorJson(Print& p)
{
  char b[560];
  int  n = 0, sz = sizeof(b);
  uint32_t now = millis();
  bool hf = trFresh(trData.msHitchR, now);
  bool pf = trFresh(trData.msPto, now);
  bool al = trAlive(now);
  float v = trFresh(trData.msGround, now) ? trData.groundKmh
          : (trFresh(trData.msWheel, now) ? trData.wheelKmh : NAN);

  n += snprintf(b + n, sz - n, "{\"st\":%u,\"out\":%u,\"hp\":", (unsigned)trStatus, trOut ? 1u : 0u);
  n = trPutNum(b, n, sz, hf ? trData.rearHitchPct : NAN, 10.0f);
  n += snprintf(b + n, sz - n, ",\"hw\":%u,\"pto\":", hf ? (unsigned)trData.rearInWork : 3u);
  n = trPutNum(b, n, sz, pf ? trData.ptoRpm : (al ? 0.0f : NAN), 1.0f);
  n += snprintf(b + n, sz - n, ",\"pe\":%u,\"v\":", pf ? (unsigned)trData.ptoEngaged : 3u);
  n = trPutNum(b, n, sz, v, 10.0f);
  n += snprintf(b + n, sz - n, ",\"fr\":%lu,\"av\":[", (unsigned long)trData.frames);
  bool first = true;
  for (uint8_t i = 0; i < 16 && n < sz - 40; i++)
  {
    const IsoValve &vl = trData.valve[i];
    if (!trFresh(vl.ms, now)) continue;
    if (!first) n += snprintf(b + n, sz - n, ",");
    first = false;
    n += snprintf(b + n, sz - n, "[%u,%u,", (unsigned)i, (unsigned)vl.state);
    n = trPutNum(b, n, sz, vl.extPct, 1.0f);
    n += snprintf(b + n, sz - n, ",");
    n = trPutNum(b, n, sz, vl.retPct, 1.0f);
    n += snprintf(b + n, sz - n, "]");
  }
  n += snprintf(b + n, sz - n, "]}");
  if (n > sz - 1) n = sz - 1;
  p.write((const uint8_t*)b, n);
}

static void trRowNum(Print& c, const char* label, const char* name, float val, int dec, const char* unit)
{
  c.print("<div class='row'><label>"); c.print(label); c.println("</label>");
  c.print("<input type='number' name='"); c.print(name);
  c.print("' value='"); c.print(val, dec);
  c.println("' step='any'>");
  c.print("<span class='unit'>"); c.print(unit); c.println("</span></div>");
}

static void trRowToggle(Print& c, const char* label, const char* name, uint8_t val)
{
  c.print("<div class='trow'><span class='tlabel'>"); c.print(label); c.println("</span>");
  c.print("<label class='sw'><input type='checkbox' name='"); c.print(name);
  c.print("' value='1'");
  if (val) c.print(" checked");
  c.println("><span class='sl'></span></label></div>");
}

static void trRowSel(Print& c, const char* label, const char* name, uint8_t v,
                     const char* const* opts, uint8_t n)
{
  c.print("<div class='row'><label>"); c.print(label);
  c.print("</label><select name='"); c.print(name); c.print("' class='zmsel'>");
  for (uint8_t i = 0; i < n; i++)
  {
    c.print("<option value='"); c.print(i); c.print("'");
    if (i == v) c.print(" selected");
    c.print(">"); c.print(opts[i]); c.print("</option>");
  }
  c.println("</select></div>");
}

// A appeler dans sendPage(), a l'interieur du <form>.
void isoTractorHtml(Print& c)
{
  static const char* const optHitch[] = { "Inactif", "Position du relevage (%)", "Indication en travail du tracteur" };
  static const char* const optPto[]   = { "Inactif", "Vitesse PTO (rpm)", "PTO embrayee" };
  static const char* const optHyd[]   = { "Inactif", "Actif" };
  static const char* const optHydSt[] = { "Sortie (extend)", "Rentree (retract)", "Flottant", "Ouvert (non bloque)" };
  static const char* const optComb[]  = { "ET (toutes les sources)", "OU (une des sources)" };
  static const char* const optPol[]   = { "Actif haut (travail = 1)", "Actif bas (travail = 0)" };

  c.println("<h2>&#128668; Tracteur ISOBUS &amp; work switch</h2>");
  c.println("<div class='azgrid'>");
  c.println("<div class='azcard'><span class='azlbl'>Relevage arriere</span><span class='azval' id='trhp'>--</span></div>");
  c.println("<div class='azcard'><span class='azlbl'>PTO arriere</span><span class='azval' id='trpto'>--</span></div>");
  c.println("<div class='azcard'><span class='azlbl'>Vitesse tracteur</span><span class='azval' id='trv'>--</span></div>");
  c.println("<div class='azcard'><span class='azlbl'>Distributeurs</span><span class='azval' id='trav'>--</span></div>");
  c.println("<div class='azcard'><span class='azlbl'>Work switch</span><span class='azval' id='trout'>--</span></div>");
  c.println("</div>");
  c.println(R"JS(<script>
function trU(){
 fetch('/tractor').then(function(r){return r.json();}).then(function(d){
  function s(i,t){document.getElementById(i).textContent=t;}
  function n(v,u){return v===null?'--':v+u;}
  s('trhp',n(d.hp===null?null:d.hp/10,' %')+(d.hw==1?' (en travail)':''));
  s('trpto',n(d.pto,' rpm')+(d.pe==1?' (embrayee)':''));
  s('trv',n(d.v===null?null:d.v/10,' km/h'));
  var a=d.av,t=[],N=['bloque','sortie','rentree','flottant'];
  for(var i=0;i<a.length;i++){var v=a[i],f=v[1]==1?v[2]:(v[1]==2?v[3]:null);
   t.push('D'+v[0]+' '+(N[v[1]]||'?')+(f!==null?' '+f+'%':''));}
  s('trav',t.length?t.join(' | '):'--');
  s('trout',['inactif','tracteur: '+(d.out?'TRAVAIL':'repos'),'repli interrupteur (pas de donnees)'][d.st]);
 }).catch(function(){});
}
setInterval(function(){if(!document.hidden)trU();},3000);trU();
</script>)JS");

  c.println("<input type='hidden' name='trForm' value='1'>");
  trRowToggle(c, "Le tracteur pilote le work switch", "trEn", trCfg.enabled);
  c.println("<div class='desc'>Si coche, remplace l'interrupteur materiel tant que les donnees du tracteur arrivent. "
            "Sans donnees depuis 2 s, l'interrupteur materiel reprend la main.</div>");
  trRowSel(c, "Source relevage arriere", "trHm", trCfg.hitchMode, optHitch, 3);
  trRowNum(c, "Seuil position relevage", "trHon", trCfg.hitchOn, 0, "%");
  trRowNum(c, "Hysteresis position", "trHhy", trCfg.hitchHyst, 0, "%");
  trRowToggle(c, "Travail quand position AU-DESSUS du seuil", "trHinv", trCfg.hitchInvert);
  c.println("<div class='desc'>Par defaut : travail quand la position est sous le seuil (relevage baisse, 0 % = bas). "
            "Coche si ton tracteur est dans l'autre sens. Regle le seuil en regardant la valeur affichee ci-dessus.</div>");
  trRowSel(c, "Source PTO arriere", "trPm", trCfg.ptoMode, optPto, 3);
  trRowNum(c, "Seuil vitesse PTO", "trPon", trCfg.ptoOn, 0, "rpm");
  trRowNum(c, "Hysteresis PTO", "trPhy", trCfg.ptoHyst, 0, "rpm");
  trRowSel(c, "Source distributeur hydraulique", "trYm", trCfg.hydMode, optHyd, 2);
  trRowNum(c, "Numero ISO du distributeur", "trYv", trCfg.hydValve, 0, "0-15");
  trRowSel(c, "Travail quand le distributeur est", "trYs", trCfg.hydState, optHydSt, 4);
  c.println("<div class='desc'>Le numero suit la norme ISO (0 = power beyond). "
            "Actionne un distributeur et regarde lequel s'affiche en haut pour trouver son numero.</div>");
  trRowSel(c, "Si plusieurs sources actives", "trCb", trCfg.combine, optComb, 2);
  trRowNum(c, "Delai avant travail", "trDon", trCfg.delayOnMs / 1000.0f, 1, "s");
  trRowNum(c, "Delai avant repos", "trDoff", trCfg.delayOffMs / 1000.0f, 1, "s");
  trRowSel(c, "Polarite envoyee a AOG", "trPol", trCfg.activeLow, optPol, 2);
  c.println("<div class='desc'>Doit correspondre a la case &laquo; Active Low &raquo; du work switch dans AgOpenGPS "
            "(comme l'interrupteur materiel actuel : actif bas).</div>");
}

//---- POST /save ---------------------------------------------------------------

static float trExtract(const String& b, const char* key, float def)
{
  String k = String(key) + "=";
  int i = b.indexOf(k);
  while (i > 0 && b[i - 1] != '&') i = b.indexOf(k, i + 1);
  if (i < 0) return def;
  int s = i + k.length();
  int e = b.indexOf('&', s);
  if (e < 0) e = b.length();
  return b.substring(s, e).toFloat();
}

// A appeler dans handlePost(). Ne fait rien si la section n'etait pas dans le formulaire.
void isoTractorWebPost(const String& body)
{
  if (trExtract(body, "trForm", 0) != 1) return;

  IsoTractorCfg c = trCfg;
  c.enabled     = trExtract(body, "trEn",   0) == 1;
  c.hitchInvert = trExtract(body, "trHinv", 0) == 1;

  int v;
  v = (int)trExtract(body, "trHm",  c.hitchMode); if (v >= 0 && v <= 2) c.hitchMode = v;
  v = (int)trExtract(body, "trPm",  c.ptoMode);   if (v >= 0 && v <= 2) c.ptoMode   = v;
  v = (int)trExtract(body, "trCb",  c.combine);   if (v >= 0 && v <= 1) c.combine   = v;
  v = (int)trExtract(body, "trPol", c.activeLow); if (v >= 0 && v <= 1) c.activeLow = v;
  v = (int)trExtract(body, "trYm",  c.hydMode);   if (v >= 0 && v <= 1) c.hydMode   = v;
  v = (int)trExtract(body, "trYv",  c.hydValve);  if (v >= 0 && v <= 15) c.hydValve = v;
  v = (int)trExtract(body, "trYs",  c.hydState);  if (v >= 0 && v <= 3) c.hydState  = v;
  v = (int)trExtract(body, "trHon", c.hitchOn);   if (v >= 0 && v <= 100) c.hitchOn  = v;
  v = (int)trExtract(body, "trHhy", c.hitchHyst); if (v >= 0 && v <= 50)  c.hitchHyst = v;
  v = (int)trExtract(body, "trPon", c.ptoOn);     if (v >= 0 && v <= 3000) c.ptoOn   = v;
  v = (int)trExtract(body, "trPhy", c.ptoHyst);   if (v >= 0 && v <= 1000) c.ptoHyst = v;
  float s;
  s = trExtract(body, "trDon",  c.delayOnMs  / 1000.0f); if (s >= 0.0f && s <= 60.0f) c.delayOnMs  = (uint16_t)(s * 1000.0f + 0.5f);
  s = trExtract(body, "trDoff", c.delayOffMs / 1000.0f); if (s >= 0.0f && s <= 60.0f) c.delayOffMs = (uint16_t)(s * 1000.0f + 0.5f);

  trCfg = c;
  trSave();
}
