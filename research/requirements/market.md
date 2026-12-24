# What the sources say about robot use, needs and barriers

Collected December 2026. Each line says who asked whom, how many and when. Task data with ids (W01, F01 ...) are in `work_data.csv`. "Derived" means we calculated it from the source.

**Short answer**

1. Robot sales are high, but they sit in Asia and in big companies. In the EU about 5 % of small firms used any robot in 2022, against 26 % of large firms.
2. Small firms buy for quality, for missing staff and for longer running hours. A robot that needs a specialist for every new part does not fit them.
3. The arm is only a part of the bill. Guides and studies put the whole project at about three times the robot price.
4. The surveys do not agree on the first barrier: cost leads in one British survey, skills in another.
5. No free source gives the split of robots by task together with payload. This is the largest hole.

## 1. Robots sold worldwide

International Federation of Robotics (IFR), an industry body that collects sales counts from robot makers:

| Item | Value | Source |
|---|---|---|
| Industrial robots installed in 2025 | 603,307 (+11 %) | [1] |
| Robots in operation, end of 2025 | 5,079,078 | [1] |
| Asia / Europe / Americas, 2025 | 457,315 / 73,054 / 57,044 | [1] |
| China / USA, 2025 | 354,226 / 38,428 | [1] |
| Electronics / automotive / metal and machinery, 2025 | 142,235 / 138,429 / 108,571 | [1] |
| Installed in 2024 (for comparison) | 542,076 | [2] |
| Cobots, latest year | 66,000, which is 11 % of all, +7 % | [3] |
| **Forecast** for 2026 / 2029 | 655,000 / 806,000 | [1] |

*Weakness of the forecast:* it comes from the body that represents the robot makers. Treat it as an opinion.

North America, orders reported to the Association for Advancing Automation (A3), an industry body:

- 2025: 7,212 cobots, 19.6 % of all robots ordered; fourth quarter 28.6 % [4].
- First quarter 2026: 1,637 cobots worth US$69.8 million, 18.1 % of robots [5]. Derived: about US$42,600 per cobot order. We do not know what is included in that price.

**Conflict:** 11 % cobots (IFR, world, installed) against 19.6 % (A3, North America, ordered). Region, counting and definition differ. Do not mix them.

By size, a market analyst says 83 % of cobots shipped in 2021 had less than 10 kg payload (F20). A peer-reviewed list of 195 models found that the largest group has more than 5 and up to 10 kg payload and 500-1000 mm reach (F21).

## 2. Who uses robots: official statistics

| Who asked | Whom, when | Result | Source |
|---|---|---|---|
| Eurostat | EU enterprises with 10 or more staff, 2022 | any robot: small 4.6 %, medium 12.0 %, large 25.8 %, all 6.3 % | [6] |
| Eurostat | same, 2022 | industrial robot: small 3.3 %, medium 10.2 %, large 22.0 % | [6] |
| Eurostat | same, 2020 | any robot: small 5.1 %, medium 13.2 %, large 28.2 %, all 6.9 % | [6] |
| Eurostat | same, 2018 | any robot: small 5 %, medium 12 %, large 25 % | [7] |
| US Census Bureau, Annual Business Survey 2019 | US firms, use in 2016-2018 | 2 % of all firms, 8.7 % of manufacturers; robot users employ 15.7 % of workers | [8] |

So the small-firm share did not grow in the EU between 2018 and 2022. We have no newer free figure.

**Why robots are used**

- EU robot users, 2022 [6]; derived as a share of users: precision and quality about 81 %, safety about 60 %, high labour cost about 47 %, hard to hire about 35 %.
- US robot users, survey of 2023 [9]: automate tasks 50.8 %, more reliable processes 43.6 %, better goods 41.8 %. The Census Bureau says these differences are not statistically significant.
- 25 cobot projects, Germany, 2016 [10], several answers allowed: efficiency 20, innovation 17, ergonomics 14, quality 10, monotony 10, flexibility 8. Only 1 named missing skilled staff.

**Why robots are not used**

- US non-users [8]: 50 % say robots do not apply to their work, 7 % say too expensive, 41 % name no obstacle. Among users, 17 % say too expensive.

The US result matters. Half of the non-users do not see a robot as a candidate at all, so price is not the first obstacle for them.

**Labour shortage.** A paper of the Council of the EU (2025) reports that at the end of 2024 lack of staff limited production for 18 % of industrial employers, 26.8 % in services and 26 % in construction [11]. Metal and machinery trades are named among the shortage jobs.

## 3. What small and medium firms say

| Who asked | Whom, how many, when | Main result | Source |
|---|---|---|---|
| Kopp et al., peer reviewed | 81 German manufacturers, 2020; 57 % of answers from large companies | Most important (scale 1-5): safety 4.83, reliability 4.81, being informed 4.75. Purchase cost only 3.60, maintenance cost 3.69 | [12] |
| Lofving et al., peer reviewed | 3 Swedish small-batch firms, about 2018 | Need: easy programming in minutes, movable, no fences, more than 10 kg, one shift without help (J26-J29) | [13] |
| Chalmers master's thesis | 3 Swedish firms with a movable robot, 2019 | Low use: grippers, software update, set-up time (J30-J32) | [14] |
| Wolffgramm et al. | 15 Dutch small firms, 36 people, published 2025 | Mostly large repeat batches; 15 of 20 operators programmed the cobot themselves (J34, J35) | [15] |
| Haddas, PhD thesis | 640 answers, Australian small manufacturers, 2025 | 53.6 % claim good knowledge of cobots | [16] |
| Fraunhofer IPA | 203 experts, Europe, winter 2024 | Safety work can exceed 20 % of engineering effort; 53 % of those with experience find present safety technology not enough (F25, F26) | [17] |
| Make UK / Infor | 135 UK companies, June-July 2023 | Skills 48 %, integration and data 41 %, cost 38 %, culture 36 % | [18] |
| Automate UK | UK users, 2024; number not given | Cost 72.6 %, unrealistic expectations 32.6 %, knowledge 30.5 %. Those who start: integration 73.1 %, skills 50 % | [19] |
| SWMAS Barometer | UK small manufacturers, 2019; number not given | 16 % use robots, 13 % plan to; belief that small volumes or awkward products rule robots out | [20] |
| Modern Machine Shop | 183 US machine shops, 2010 | 63 % low volume and high mix; 4-11 % use tending robots (J23, J24) | [21] |

**Conflicts**

- *Cost first or skills first?* Automate UK is a suppliers' body and asked about starting. Make UK is a manufacturers' body and asked about investing. In the German study purchase cost is rated low, but more than half of the answers come from large firms.
- *Use by small firms:* 16 % (UK Barometer, manufacturers only) against 4.6 % (Eurostat, all sectors, 10-49 staff). The groups are different.

**What projects cost**

- US government success stories: US$80,000, 40,165 and 55,000 (J17-J19).
- A US government guide advises to plan about three times the cobot price for integration (J20). The same guide reports cases with much lower cost. The German study says the robot is about one third of the whole (F08). The two rules are close but not the same.
- One US metal firm reported payback in 6.5 months (F19), one Czech shop 12 months (J16). These are success stories. We found no matching count of failed projects.

## 4. Warehouses

Two yearly magazine surveys by Peerless Research Group, answered by readers of materials-handling magazines:

| Survey | Number | Use of robots | Other |
|---|---|---|---|
| Intralogistics robotics 2025 [22] | 217 | 48 % use, 32 % plan within 3 years | 83 % call safety important; 84 % satisfied; 30 % neutral or unhappy about total cost |
| Intralogistics robotics 2026 [23] | 166 | 52 % use | 67 % name labour cost as the one main reason; 21 % say results fell short; 11 % missed targets for return, reliability or integration cost |
| Industry outlook, December 2024 [24] | 110 | 13 % use robot arms, 32 % will evaluate them | average revenue US$346 million |

In the 2026 survey 57 % of firms that plan robots name order or case picking. Palletizing is ranked as the hardest problem but only eighth among planned robot types.

**Conflict and bias:** 48-52 % use here against about 6 % in Eurostat. Magazine readers with an interest in robots answered, "robot" includes vehicles, and 13 % of the 2025 answers came from integrators and 9 % from sellers. Use these surveys for *reasons*, not for market share.

## 5. What this means for an arm of 0.5-1 m reach

- The size class is crowded: it is the largest group on sale (F21). Low price alone is not a new offer.
- The unserved users are small firms with changing work. They ask for programming in minutes, few or no fences, and unattended hours (J27, J29).
- The price of the arm is about one third of the project (F08). A cheap arm that needs more integration work loses its advantage. This is our conclusion from the data, not a survey result.

## 6. Sources

1. IFR, World Robotics 2026 executive summary: https://ifr.org/img/worldrobotics/Executive_Summary_WR_2026_-_Industrial_Robots.pdf
2. IFR, World Robotics 2025 executive summary: https://ifr.org/img/worldrobotics/Executive_Summary_WR_2025_Industrial_Robots.pdf
3. IFR president's report, 2026: https://ifr.org/news/presidents-report-by-jane-heffner-3-2026/1
4. A3 order figures 2025, in Power & Motion: https://powermotiontech.com/55356848
5. A3 article on small manufacturers, 2026: https://www.automate.org/robotics/industry-insights/small-manufacturers-are-supposed-to-be-automations-next-big-market-what-s-stopping-them
6. Eurostat table isoc_eb_p3d, read through the data service: https://ec.europa.eu/eurostat/api/dissemination/statistics/1.0/data/isoc_eb_p3d?geo=EU27_2020&lang=en
7. Eurostat news, January 2019: https://ec.europa.eu/eurostat/web/products-eurostat-news/-/ddn-20190121-1
8. Acemoglu et al., Automation and the Workforce, November 2022, Table 4: https://shapingwork.mit.edu/wp-content/uploads/2023/10/Acemoglu-et-al-Nov-2022.pdf
9. US Census Bureau, September 2025: https://www.census.gov/library/stories/2025/09/technology-impact.html
10. Fraunhofer IAO, Lightweight robots in manual assembly, 2016, Fig. 5: https://www.engineering-produktion.iao.fraunhofer.de/content/dam/iao/tim/Bilder/Projekte/LBR/Studie-Leichtbauroboter-Fraunhofer-IAO-2016-EN.pdf
11. Council of the EU, ST 14896/2025: https://data.consilium.europa.eu/doc/document/ST-14896-2025-INIT/en/pdf
12. Kopp et al. 2020: https://link.springer.com/content/pdf/10.1007/s00170-020-06398-0.pdf
13. Lofving et al. 2018: https://research.chalmers.se/publication/510354/file/510354_Fulltext.pdf
14. Chalmers thesis E2019:040: https://publications.lib.chalmers.se/records/fulltext/257039/257039.pdf
15. Wolffgramm et al. 2025: https://publications.tno.nl/publication/34644498/yNIVqPoH/wolffgramm-2025-zooming.pdf
16. Haddas, University of Technology Sydney, 2025: https://opus.lib.uts.edu.au/bitstream/10453/195482/1/thesis.pdf
17. Fraunhofer IPA safety study, 2025: https://www.ipa.fraunhofer.de/content/dam/ipa/de/documents/Publikationen/Studien/Safety_Study_AI-Innovation-Center.pdf
18. Make UK, 30 October 2023: https://www.makeuk.org/news-and-events/news/2023/10/30/industry-risks-falling-behind-on-ai-and-automation-as-competitors-steal-a-march
19. Automate UK survey, reported by Food Manufacture, April 2024: https://www.foodmanufacture.co.uk/Article/2024/04/15/automation-biggest-challenge-for-manufacturers
20. SWMAS Barometer, December 2019, reported by Business News Wales: https://businessnewswales.com/16-of-uk-sme-manufacturing-businesses-have-adopted-robots/
21. Modern Machine Shop, 2011: https://mmsonline.com/articles/see-how-you-stack-up
22. Modern Materials Handling, 2025: https://www.mmh.com/article/2025_intralogistics_robotics_study_a_tectonic_shift
23. Modern Materials Handling, 2026: https://www.mmh.com/article/2026_intralogistics_robotics_survey_robotics_moves_into_the_mainstream
24. Logistics Management, outlook 2025: https://www.logisticsmgmt.com/article/2025_outook_survey_warehouse_automation_comes_into_full_focus

Sources 4, 18, 19, 20 and 22-24 are press reports or articles about surveys. We did not see the questionnaires.
